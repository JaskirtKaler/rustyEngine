//! One stdio connection, one simulation owner. Only the SDK writes to stdout.
use rusty_engine::agent::{
    link::{CancelHandle, Client},
    session::{self, Command, Local, Profile, SENSOR_RESET_SEED, View},
};

use rmcp::{
    ErrorData, RoleServer, ServerHandler, ServiceExt,
    handler::server::{
        common::reject_cursor,
        tool::{schema_for_input, schema_for_output},
    },
    model::{
        CallToolRequestParams, CallToolResponse, CallToolResult, ContentBlock, Implementation,
        JsonObject, ListToolsResult, PaginatedRequestParams, ServerCapabilities, ServerConfig,
        Tool, ToolAnnotations,
    },
    service::{QuitReason, RequestContext, ServerInitializeError},
    transport::{async_rw::AsyncRwTransport, stdio_pipes},
};
use schemars::JsonSchema;
use serde::{Deserialize, de::DeserializeOwned};
use serde_json::{Value, json};

use std::{
    error::Error,
    pin::Pin,
    sync::Arc,
    task::{Context, Poll},
    thread,
    time::Duration,
};
use tokio::{
    io::{AsyncRead, ReadBuf},
    sync::{mpsc, oneshot},
};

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

// Derive the limited contract from the full contract so that the units,
// array lengths, and bounds all track the simulator. The resulting schemas
// also serve as the field allowlist when formatting replies.
fn limit_to_sensors(tool: &mut Tool) {
    fn retain(schema: &mut JsonObject, fields: &[&str]) {
        schema["properties"]
            .as_object_mut()
            .unwrap()
            .retain(|k, _| fields.contains(&k.as_str()));
        schema["required"]
            .as_array_mut()
            .unwrap()
            .retain(|k| fields.contains(&k.as_str().unwrap()));
    }
    let output = Arc::make_mut(tool.output_schema.as_mut().unwrap());
    match tool.name.as_ref() {
        "rover_status" => {
            retain(
                output,
                &[
                    "api_version",
                    "instance_id",
                    "next_op",
                    "task",
                    "task_version",
                    "tick_hz",
                    "action_ticks",
                    "time_limit_ticks",
                    "mode",
                    "capture_supported",
                    "episode_id",
                    "tick",
                    "state",
                    "controller",
                    "profile",
                ],
            );
        }
        "rover_capture" => {
            for schema in [Arc::make_mut(&mut tool.input_schema), &mut *output] {
                schema["properties"]["view"] = json!({"type":"string","enum":["first_person"]});
            }
            output["properties"]["camera_position_m"] = json!({"type":"null"});
            output["properties"]["camera_xyzw"] = json!({"type":"null"});
            output["properties"]["inspector_visible"] = json!({"type":"boolean","const":false});
        }
        "rover_reset" | "rover_observe" | "rover_step" => {
            if tool.name == "rover_reset" {
                Arc::make_mut(&mut tool.input_schema)["properties"]["seed"] = json!({
                    "type":"string", "enum":[SENSOR_RESET_SEED],
                    "description":"Fixed placeholder. The viewer reuses its private forest seed."
                });
            }
            retain(
                output,
                &[
                    "api_version",
                    "instance_id",
                    "next_op",
                    "episode_id",
                    "tick",
                    "from_tick",
                    "ticks_advanced",
                    "observation",
                    "terminated",
                    "truncated",
                    "reason",
                ],
            );
            let defs = output["$defs"].as_object_mut().unwrap();
            defs.remove("Settings");
            let observation = defs["Observation"].as_object_mut().unwrap();
            observation.remove("description");
            retain(observation, &["lidar_m", "lidar_valid", "lidar_age_ticks"]);
        }
        _ => {}
    }
}

// The paired endpoint only exposes mode and approval state until the
// operator grants this lease. Advertise both shapes without optional data
// sneaking into the pending response.
fn attach_status_schema(tool: &mut Tool, sensors_only: bool) {
    let schema = Arc::make_mut(tool.output_schema.as_mut().unwrap());
    schema["properties"]["mode"] = json!({"const":"attach"});
    schema["properties"]["profile"] =
        json!({"const": if sensors_only { Profile::SensorsOnly } else { Profile::Developer }});
    schema.insert(
        "oneOf".into(),
        json!([
            {"properties":{"controller":{"const":"pending"}}, "maxProperties":2},
            {"properties":{"controller":{"const":"approved"}}, "required":schema["required"]},
        ]),
    );
    schema.insert("required".into(), json!(["mode", "controller"]));
}

fn retain_advertised_fields(tool: &Tool, value: &mut Value) {
    let schema = tool.output_schema.as_ref().unwrap();
    if let Some(object) = value.as_object_mut() {
        if tool.name == "rover_status" && object.get("controller").is_some_and(|v| v != "approved")
        {
            object.retain(|key, _| matches!(key.as_str(), "controller" | "mode"));
            return;
        }
        object.retain(|key, _| schema["properties"].get(key).is_some());
        if let Some(lidar) = object.get_mut("observation").and_then(Value::as_object_mut) {
            let fields = &schema["$defs"]["Observation"]["properties"];
            lidar.retain(|key, _| fields.get(key).is_some());
        }
    }
}

fn tools(attached: bool, sensors_only: bool) -> Vec<Tool> {
    let mut tools = vec![
        if attached {
            tool::<Status, session::ViewerStatus>(
                "rover_status",
                "Check viewer approval. While pending only mode and controller are available. Wait for local approval before resetting or driving.",
                true,
            )
        } else {
            tool::<Status, session::StatusResult>(
                "rover_status",
                "Check the local forest session and current operation number without advancing time. Call this first.",
                true,
            )
        },
        tool::<session::Reset, session::ResetResult>(
            "rover_reset",
            if sensors_only {
                "Reset the current forest at tick zero with seed placeholder \"0\". Copy instance_id, next_op (as op), episode_id and tick from approved status."
            } else {
                "Start a seeded forest at tick zero. Replaces the current episode. Copy instance_id, next_op (as op), episode_id and tick from status. Use viewer_seed when attached. An idle session has a null episode ID."
            },
            false,
        ),
        tool::<session::Observe, session::ObserveResult>(
            "rover_observe",
            "Read the latest observation without advancing time. Sensor age -1 means unsampled. Use lidar_valid to mask missing ranges.",
            true,
        ),
        tool::<session::Step, session::StepResult>(
            "rover_step",
            "Drive for up to 12 physics ticks, then pause. Use the last next_op as op and tick as expected_tick. Positive turn rotates right. Check both ending flags before stepping again.",
            false,
        ),
    ];
    if attached {
        tools.push(tool::<session::Capture, session::CaptureResult>(
            "rover_capture",
            if sensors_only {
                "After reset, get a first_person PNG without inspector or camera pose. Copy tick as expected_tick and use the current episode_id. Leaves physics paused."
            } else {
                "Get an approved viewer PNG. first_person hides the inspector and returns null camera pose. Other views include both. Copy viewer_tick as expected_tick and the current episode_id (null before reset). Leaves physics paused."
            },
            true,
        ));
    }
    if sensors_only {
        tools.iter_mut().for_each(limit_to_sensors);
    }
    if attached {
        attach_status_schema(&mut tools[0], sensors_only);
    }
    tools
}

fn parse_request(request: CallToolRequestParams, sensors_only: bool) -> Result<Command, ErrorData> {
    fn parse<T: DeserializeOwned>(value: Value) -> Result<T, ErrorData> {
        serde_json::from_value(value).map_err(|err| {
            let detail = err.to_string().chars().take(200).collect::<String>();
            ErrorData::invalid_params(format!("Invalid tool arguments: {detail}"), None)
        })
    }
    let args = Value::Object(request.arguments.unwrap_or_default());
    match request.name.as_ref() {
        "rover_status" => parse::<Status>(args).map(|_| Command::Status),
        "rover_reset" if sensors_only && args["seed"] != SENSOR_RESET_SEED => Err(
            ErrorData::invalid_params("Use seed placeholder \"0\".", None),
        ),
        "rover_reset" => parse(args).map(Command::Reset),
        "rover_observe" => parse(args).map(Command::Observe),
        "rover_step" => parse(args).map(Command::Step),
        "rover_capture" if sensors_only && args["view"] != View::FirstPerson.name() => Err(
            ErrorData::invalid_params("Only first_person is available.", None),
        ),
        "rover_capture" => parse(args).map(Command::Capture),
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
    sensors_only: bool,
}

impl ServerHandler for Server {
    fn get_info(&self) -> ServerConfig {
        ServerConfig::new(ServerCapabilities::builder().enable_tools().build())
            .with_server_info(Implementation::new("rusty-engine-mcp", env!("CARGO_PKG_VERSION")))
            .with_instructions(if self.sensors_only {
                "Use rover_status first. Navigate using first_person PNGs and LiDAR only. Reset, observe and step return LiDAR in observation. Send one mutation at a time. On an uncertain result, retry the identical operation or read status."
            } else {
                "Use rover_status first. Send one mutation at a time. On an uncertain result, retry the identical operation or read status."
            })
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
        let tool = self
            .get_tool(&request.name)
            .ok_or_else(|| ErrorData::invalid_params("Unknown rover tool", None))?;
        let command = parse_request(request, self.sensors_only)?;
        let view = match &command {
            Command::Capture(capture) => Some(capture.view.name()),
            _ => None,
        };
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
            Ok(Ok(Ok(mut value))) => {
                // Keep binary data out of the model's text and structured metadata.
                let mut image = None;
                if let Some(view) = view {
                    let first_person = view == View::FirstPerson.name();
                    if value["view"] != view
                        || (first_person && value["inspector_visible"] != false)
                    {
                        return Err(ErrorData::internal_error(
                            "Viewer returned an unexpected camera view.",
                            None,
                        ));
                    }
                    if first_person {
                        value["camera_position_m"] = Value::Null;
                        value["camera_xyzw"] = Value::Null;
                    }
                    let Some(Value::String(png)) =
                        value.as_object_mut().and_then(|m| m.remove("_png"))
                    else {
                        return Err(ErrorData::internal_error(
                            "Viewer did not return an image.",
                            None,
                        ));
                    };
                    image = Some(ContentBlock::image(png, "image/png"));
                }
                if self.sensors_only
                    || view == Some(View::FirstPerson.name())
                    || tool.name == "rover_status"
                {
                    retain_advertised_fields(&tool, &mut value);
                }
                let mut result = CallToolResult::structured(value);
                result.content.extend(image);
                result
            }
            Ok(Ok(Err(mut error))) => {
                if self.sensors_only
                    && let Some(fields) = error.as_object_mut()
                {
                    fields.retain(|key, _| matches!(key.as_str(), "code" | "message" | "status"));
                    if let Some(status) = fields.get_mut("status") {
                        retain_advertised_fields(&self.get_tool("rover_status").unwrap(), status);
                    }
                }
                CallToolResult::structured_error(error)
            }
            Ok(Err(_)) => return Err(stopped()),
            Err(_) => CallToolResult::structured_error(json!({
                "code":"timeout", "message":"Outcome unknown. Read rover_status or retry the identical operation."
            })),
        };
        let limit = MAX_RESULT_BYTES + if view.is_some() { 4 * 1024 * 1024 } else { 0 };
        if serde_json::to_vec(&result).expect("JSON tool result").len() > limit {
            return Err(ErrorData::internal_error(
                "Tool result exceeds byte limit. Check rover_status.",
                None,
            ));
        }
        Ok(result.into())
    }
}

// rmcp drains pending calls on EOF. Revoke motion immediately, before that
// grace period, even if the viewer is still executing an action or capture.
struct ControllerInput<R> {
    stream: R,
    cancel: Option<CancelHandle>,
}

impl<R: AsyncRead + Unpin> AsyncRead for ControllerInput<R> {
    fn poll_read(
        mut self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &mut ReadBuf<'_>,
    ) -> Poll<std::io::Result<()>> {
        let room = buf.remaining();
        let result = Pin::new(&mut self.stream).poll_read(cx, buf);
        if result.is_ready()
            && room != 0
            && buf.remaining() == room
            && let Some(handle) = self.cancel.take()
        {
            handle.cancel();
        }
        result
    }
}

#[tokio::main(flavor = "current_thread")]
async fn serve(
    queue: mpsc::Sender<Job>,
    cancel: Option<CancelHandle>,
    sensors_only: bool,
) -> Result<(), Box<dyn Error>> {
    let (read, write) = stdio_pipes();
    let attached = cancel.is_some();
    let read = ControllerInput {
        stream: read,
        cancel,
    };
    let transport =
        AsyncRwTransport::new_server(read, write).with_max_line_length(MAX_REQUEST_BYTES);
    let server = Server {
        queue,
        tools: tools(attached, sensors_only),
        sensors_only,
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
    let mut args: Vec<_> = std::env::args().skip(1).collect();
    let sensors_only = args.last().is_some_and(|arg| arg == "--sensors-only");
    if sensors_only {
        args.pop();
    }
    let client = match args.as_slice() {
        [] if !sensors_only => None,
        [mode, local] if !sensors_only && mode == "--mode" && local == "local" => None,
        [mode, attach, flag, name]
            if mode == "--mode" && attach == "attach" && flag == "--endpoint" =>
        {
            let requested = if sensors_only {
                Profile::SensorsOnly
            } else {
                Profile::Developer
            };
            Some(
                Client::connect_with_profile(name, requested)
                    .map_err(|e| format!("Cannot attach to {name}: {e}"))?,
            )
        }
        _ => {
            return Err(
                "Usage: rusty-engine-mcp [--mode local | --mode attach --endpoint NAME [--sensors-only]]".into(),
            );
        }
    };
    // Use the narrower of the viewer's ceiling and the relay's request.
    let sensors_only = client
        .as_ref()
        .is_some_and(|c| c.profile() == Profile::SensorsOnly);
    let cancel = client.as_ref().map(Client::cancel_handle);
    let (queue, mut jobs) = mpsc::channel::<Job>(QUEUE_SIZE);
    let owner = thread::Builder::new()
        .name("rover-owner".into())
        .spawn(move || {
            if let Some(mut client) = client {
                while let Some(job) = jobs.blocking_recv() {
                    let request = serde_json::to_value(job.command).expect("typed viewer command");
                    match client.request(request) {
                        Ok(result) => {
                            let _ = job.reply.send(result);
                        }
                        Err(error) => {
                            let message = format!(
                                "Viewer connection ended ({error}). Reconnect and check status."
                            );
                            let _ = job
                                .reply
                                .send(Err(json!({"code":"viewer_disconnected","message":message})));
                            break;
                        }
                    }
                }
            } else {
                let mut local = Local::default();
                while let Some(job) = jobs.blocking_recv() {
                    let _ = job.reply.send(local.handle(job.command));
                }
            }
        })?;
    // On EOF, stop an in-flight remote command as well as the stdio relay.
    let result = serve(queue, cancel.clone(), sensors_only);
    if let Some(cancel) = cancel {
        cancel.cancel();
    }
    owner.join().map_err(|_| "Simulation owner panicked")?;
    result
}
