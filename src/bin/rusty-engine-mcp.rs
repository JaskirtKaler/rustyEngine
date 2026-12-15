//! One stdio connection, one simulation owner. Only the SDK writes to stdout.
#[path = "mcp/session.rs"]
mod session;

use rmcp::{
    ErrorData, RoleServer, ServerHandler, ServiceExt,
    handler::server::{
        common::reject_cursor,
        tool::{schema_for_input, schema_for_output},
    },
    model::{
        CallToolRequestParams, CallToolResponse, CallToolResult, Implementation, JsonObject,
        ListToolsResult, PaginatedRequestParams, ServerCapabilities, ServerConfig, Tool,
        ToolAnnotations,
    },
    service::{QuitReason, RequestContext, ServerInitializeError},
    transport::{async_rw::AsyncRwTransport, stdio_pipes},
};
use schemars::JsonSchema;
use serde::{Deserialize, de::DeserializeOwned};
use serde_json::{Value, json};
use session::{Command, Session};
use std::{error::Error, sync::Arc, thread, time::Duration};
use tokio::sync::{mpsc, oneshot};

const MAX_REQUEST_BYTES: usize = 64 * 1024;
const MAX_RESULT_BYTES: usize = 32 * 1024;
const QUEUE_SIZE: usize = 8;

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct Status {}

// Schemars emits Rust number widths (such as uint64) as OpenAPI formats.
// Strict JSON Schema clients can reject these. Preserve the numeric bounds.
fn portable_schema(mut schema: Arc<JsonObject>) -> Arc<JsonObject> {
    fn visit(value: &mut Value) {
        match value {
            Value::Object(map) => {
                if matches!(
                    map.get("type").and_then(Value::as_str),
                    Some("integer" | "number")
                ) {
                    map.remove("format");
                }
                map.values_mut().for_each(visit);
            }
            Value::Array(items) => items.iter_mut().for_each(visit),
            _ => {}
        }
    }
    let object = Arc::make_mut(&mut schema);
    object.entry("properties").or_insert_with(|| json!({}));
    object.values_mut().for_each(visit);
    schema
}

fn tool<I: JsonSchema + 'static, O: JsonSchema + 'static>(
    name: &'static str,
    description: &'static str,
    read_only: bool,
) -> Tool {
    let input = schema_for_input::<I>().expect("tool inputs are objects");
    Tool::new(name, description, portable_schema(input))
        .with_raw_output_schema(portable_schema(schema_for_output::<O>()))
        .with_annotations(
            ToolAnnotations::new()
                .read_only(read_only)
                .destructive(name == "rover_reset")
                .idempotent(true)
                .open_world(false),
        )
}

fn tools() -> Vec<Tool> {
    vec![
        tool::<Status, session::StatusResult>(
            "rover_status",
            "Check the local forest session and current operation number without advancing time. Call this first.",
            true,
        ),
        tool::<session::Reset, session::ResetResult>(
            "rover_reset",
            "Start a seeded forest at tick zero. Replaces the current episode. Copy instance_id, next_op (as op), episode_id and tick from status. An idle session has a null episode ID.",
            false,
        ),
        tool::<session::Observe, session::ObserveResult>(
            "rover_observe",
            "Read the latest observation without advancing time or awarding reward. Sensor age -1 means unsampled. Use lidar_valid to mask missing ranges.",
            true,
        ),
        tool::<session::Step, session::StepResult>(
            "rover_step",
            "Drive for up to 12 physics ticks, then pause. Use the last next_op as op and tick as expected_tick. Positive turn rotates right. Check both ending flags before stepping again.",
            false,
        ),
    ]
}

fn parse_request(request: CallToolRequestParams) -> Result<Command, ErrorData> {
    fn parse<T: DeserializeOwned>(value: Value) -> Result<T, ErrorData> {
        serde_json::from_value(value).map_err(|err| {
            let detail = err.to_string().chars().take(200).collect::<String>();
            ErrorData::invalid_params(format!("Invalid tool arguments: {detail}"), None)
        })
    }
    let args = Value::Object(request.arguments.unwrap_or_default());
    match request.name.as_ref() {
        "rover_status" => parse::<Status>(args).map(|_| Command::Status),
        "rover_reset" => parse(args).map(Command::Reset),
        "rover_observe" => parse(args).map(Command::Observe),
        "rover_step" => parse(args).map(Command::Step),
        _ => Err(ErrorData::invalid_params("Unknown rover tool", None)),
    }
}

struct Job {
    command: Command,
    reply: oneshot::Sender<Result<Value, Value>>,
}

struct Server {
    queue: mpsc::Sender<Job>,
    tools: Vec<Tool>,
}

impl ServerHandler for Server {
    fn get_info(&self) -> ServerConfig {
        ServerConfig::new(ServerCapabilities::builder().enable_tools().build())
            .with_server_info(Implementation::new("rusty-engine-mcp", env!("CARGO_PKG_VERSION")))
            .with_instructions("Use rover_status first. Send one mutation at a time. On an uncertain result, retry the identical operation or read status.")
    }

    fn get_tool(&self, name: &str) -> Option<Tool> {
        self.tools.iter().find(|t| t.name == name).cloned()
    }

    async fn list_tools(
        &self,
        request: Option<PaginatedRequestParams>,
        _: RequestContext<RoleServer>,
    ) -> Result<ListToolsResult, ErrorData> {
        reject_cursor(request.as_ref())?;
        Ok(ListToolsResult::with_all_items(self.tools.clone()))
    }

    async fn call_tool(
        &self,
        request: CallToolRequestParams,
        _: RequestContext<RoleServer>,
    ) -> Result<CallToolResponse, ErrorData> {
        let command = parse_request(request)?;
        let (reply, receiver) = oneshot::channel();
        let stopped =
            || ErrorData::internal_error("Simulation owner stopped. Restart the server.", None);
        match self.queue.try_send(Job { command, reply }) {
            Ok(()) => {}
            Err(mpsc::error::TrySendError::Closed(_)) => return Err(stopped()),
            Err(mpsc::error::TrySendError::Full(_)) => {
                return Ok(CallToolResult::structured_error(json!({
                    "code":"busy", "message":"Queue full. Check rover_status before retrying."
                }))
                .into());
            }
        }
        // Dropping a waiter never cancels an accepted simulation operation.
        let result = match tokio::time::timeout(Duration::from_secs(30), receiver).await {
            Ok(Ok(Ok(value))) => CallToolResult::structured(value),
            Ok(Ok(Err(error))) => CallToolResult::structured_error(error),
            Ok(Err(_)) => return Err(stopped()),
            Err(_) => CallToolResult::structured_error(json!({
                "code":"timeout", "message":"Outcome unknown. Read rover_status or retry the identical operation."
            })),
        };
        if serde_json::to_vec(&result).expect("JSON tool result").len() > MAX_RESULT_BYTES {
            return Err(ErrorData::internal_error(
                "Tool result exceeds byte limit. Check rover_status.",
                None,
            ));
        }
        Ok(result.into())
    }
}

#[tokio::main(flavor = "current_thread")]
async fn serve(queue: mpsc::Sender<Job>) -> Result<(), Box<dyn Error>> {
    let (read, write) = stdio_pipes();
    let transport =
        AsyncRwTransport::new_server(read, write).with_max_line_length(MAX_REQUEST_BYTES);
    let server = Server {
        queue,
        tools: tools(),
    };
    match server.serve(transport).await {
        Ok(service) => {
            if let QuitReason::JoinError(error) = service.waiting().await? {
                return Err(error.into());
            }
        }
        // A client can probe discovery and disconnect before initialization.
        Err(ServerInitializeError::ConnectionClosed(_)) => {}
        Err(error) => return Err(error.into()),
    }
    Ok(())
}

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    if !args.is_empty() && args != ["--mode", "local"] {
        return Err("Usage: rusty-engine-mcp [--mode local]".into());
    }
    let (queue, mut jobs) = mpsc::channel::<Job>(QUEUE_SIZE);
    let owner = thread::Builder::new()
        .name("rover-owner".into())
        .spawn(move || {
            let mut session = Session::new();
            while let Some(job) = jobs.blocking_recv() {
                let result = session.handle(job.command);
                let _ = job.reply.send(result);
            }
        })?;
    // EOF drops the async runtime and all senders. Drain accepted work and
    // destroy Bevy on the same thread that created it.
    let result = serve(queue);
    owner.join().map_err(|_| "Simulation owner panicked")?;
    result
}
