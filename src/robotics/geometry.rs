//! Static, opaque, indexed triangles with flat PBR colors. The converter
//! checks the binary payload before making it available to the renderer.
use gltf::{
    Gltf,
    accessor::{DataType, Dimensions},
    buffer::Source,
    mesh::{Mode, Semantic},
};

// Apply limits to expanded draws and decoded arrays. Reusing the same
// accessors in many primitives can be much more expensive than the file.
const MAX_VERTICES: usize = 250_000;
const MAX_INDICES: usize = 750_000;
const MAX_INSTANCES: usize = 2048;
const MAX_NODES: usize = 512;

pub(super) fn parse(data: &[u8]) -> Result<Gltf, String> {
    if data.len() < 20 || data[8..12] != (data.len() as u32).to_le_bytes() {
        return Err("invalid GLB header length".into());
    }
    let glb = gltf::binary::Glb::from_slice(data).map_err(|e| e.to_string())?;
    if glb.json.len() > 1024 * 1024 {
        return Err("GLB JSON exceeds 1 MiB".into());
    }
    let json: gltf::json::Root = serde_json::from_slice(&glb.json).map_err(|e| {
        format!(
            "invalid GLB JSON at line {} column {}",
            e.line(),
            e.column()
        )
    })?;
    if json.nodes.len() > MAX_NODES
        || json
            .nodes
            .iter()
            .filter_map(|n| n.children.as_ref())
            .map(Vec::len)
            .sum::<usize>()
            > MAX_NODES
    {
        return Err("GLB nodes or child links exceed 512".into());
    }
    if json.meshes.len() > 256
        || json
            .meshes
            .iter()
            .map(|m| m.primitives.len())
            .sum::<usize>()
            > 512
    {
        return Err("GLB exceeds 256 meshes or 512 primitives".into());
    }
    if !json.images.is_empty()
        || !json.textures.is_empty()
        || !json.animations.is_empty()
        || !json.skins.is_empty()
    {
        return Err("schema 1 supports static meshes with untextured PBR colors".into());
    }
    // gltf-json 1.4 looks up POSITION bounds during validation. Check the
    // accessor index before passing the document to that validator.
    for mesh in &json.meshes {
        for p in &mesh.primitives {
            if p.attributes
                .values()
                .any(|i| i.value() >= json.accessors.len())
            {
                return Err("mesh attribute accessor index out of bounds".into());
            }
        }
    }
    let document =
        gltf::Document::from_json(json).map_err(|_| "invalid GLB document references or schema")?;
    let glb = Gltf {
        document,
        blob: glb.bin.map(|v| v.into_owned()),
    };
    check_layout(&glb)?;
    Ok(glb)
}

fn check_layout(glb: &Gltf) -> Result<(), String> {
    let size = glb
        .blob
        .as_deref()
        .ok_or("expected an embedded GLB binary buffer")?
        .len();
    let buffer = glb.buffers().next().ok_or("missing GLB buffer")?;
    if glb.buffers().len() != 1 || !matches!(buffer.source(), Source::Bin) || buffer.length() > size
    {
        return Err("expected one complete internal GLB buffer".into());
    }
    let instances = glb
        .nodes()
        .filter_map(|n| n.mesh())
        .map(|m| m.primitives().len())
        .sum::<usize>();
    if instances > MAX_INSTANCES {
        return Err("GLB exceeds 2048 primitive instances".into());
    }
    for a in glb.accessors() {
        let view = a
            .view()
            .ok_or("expected a dense GLB accessor with bufferView")?;
        let stride = view.stride().unwrap_or(a.size());
        let end = a
            .offset()
            .saturating_add(stride.saturating_mul(a.count().saturating_sub(1)))
            .saturating_add(a.size());
        if a.sparse().is_some()
            || a.count() == 0
            || stride < a.size()
            || view.offset().saturating_add(view.length()) > buffer.length()
            || end > view.length()
        {
            return Err(format!(
                "accessors[{}] requires a valid dense range in its bufferView",
                a.index()
            ));
        }
    }

    let mut vertices = MAX_VERTICES;
    let mut indices = MAX_INDICES;
    for p in glb.meshes().flat_map(|m| m.primitives()) {
        if p.mode() != Mode::Triangles || p.morph_targets().next().is_some() {
            return Err("expected static TRIANGLES".into());
        }
        let position = p.get(&Semantic::Positions).ok_or("missing mesh POSITION")?;
        let normal = p.get(&Semantic::Normals).ok_or("missing mesh NORMAL")?;
        if [&position, &normal]
            .iter()
            .any(|a| a.data_type() != DataType::F32 || a.dimensions() != Dimensions::Vec3)
            || normal.count() != position.count()
        {
            return Err("POSITION and NORMAL need matching float VEC3 accessors".into());
        }
        let index = p.indices().ok_or("expected indexed triangles")?;
        if index.dimensions() != Dimensions::Scalar
            || !matches!(
                index.data_type(),
                DataType::U8 | DataType::U16 | DataType::U32
            )
            || !index.count().is_multiple_of(3)
        {
            return Err("indices need unsigned triangle triples".into());
        }
        vertices = vertices
            .checked_sub(position.count())
            .ok_or("decoded vertices exceed 250000")?;
        indices = indices
            .checked_sub(index.count())
            .ok_or("decoded indices exceed 750000")?;
    }
    Ok(())
}

pub(super) struct Primitive {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub indices: Vec<u32>,
    pub color: [f32; 4],
    pub metallic: f32,
    pub roughness: f32,
}

pub(super) fn read(glb: &Gltf) -> Result<Vec<Vec<Primitive>>, String> {
    let bytes = glb
        .blob
        .as_deref()
        .ok_or("expected an embedded GLB binary buffer")?;
    let mut meshes = vec![];
    for mesh in glb.meshes() {
        let mut batches = vec![];
        for p in mesh.primitives() {
            let reader = p.reader(|_| Some(bytes));
            let positions: Vec<_> = reader
                .read_positions()
                .ok_or("missing mesh POSITION")?
                .collect();
            let normals: Vec<_> = reader
                .read_normals()
                .ok_or("missing mesh NORMAL")?
                .collect();
            let indices: Vec<_> = reader
                .read_indices()
                .ok_or("expected indexed triangles")?
                .into_u32()
                .collect();
            let pbr = p.material().pbr_metallic_roughness();
            let batch = Primitive {
                positions,
                normals,
                indices,
                color: pbr.base_color_factor(),
                metallic: pbr.metallic_factor(),
                roughness: pbr.roughness_factor(),
            };
            if !batch.metallic.is_finite()
                || !batch.roughness.is_finite()
                || batch.color.iter().any(|x| !x.is_finite())
                || batch.positions.len() != batch.normals.len()
                || batch.indices.is_empty()
                || !batch.indices.len().is_multiple_of(3)
                || batch
                    .positions
                    .iter()
                    .chain(&batch.normals)
                    .flatten()
                    .any(|x| !x.is_finite())
                || batch
                    .indices
                    .iter()
                    .any(|&i| i as usize >= batch.positions.len())
            {
                return Err(format!(
                    "meshes[{}] invalid triangle or normal data",
                    mesh.index()
                ));
            }
            batches.push(batch);
        }
        if batches.is_empty() {
            return Err(format!("meshes[{}] has no primitives", mesh.index()));
        }
        meshes.push(batches);
    }
    Ok(meshes)
}
