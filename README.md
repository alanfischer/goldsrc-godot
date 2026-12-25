# goldsrc-godot

A Godot 4.7+ GDExtension for loading GoldSrc (Half-Life 1) engine assets: BSP maps, MDL models, SPR sprites, and WAD texture archives.

![TFC ravine.bsp loaded in the Godot editor](docs/ravine_godot_editor.png)

## Features

### BSP Maps
- BSP30 (Half-Life / GoldSrc) and BSP29 (Quake) formats with face-based mesh generation — Quake v29 maps have their global-palette textures and grayscale lightmaps normalized to the v30 representation
- Atlas-packed lightmaps with 64 lightstyle channels and runtime rebaking
- Embedded and WAD-referenced textures with transparency (`{` prefix alpha-scissor)
- Animated textures (`+0name` … `+9name` / `+aname` … `+jname` alternates) — on the lightstyle shader, each sequence is a frame array cycled on the GPU at 10 FPS, and the other sequence follows it in the array: set a brush entity's `entity_frame` instance uniform (`set_instance_shader_parameter`) on its `MeshInstance3D`s to a nonzero value to draw it, as GoldSrc does while `pev->frame` is nonzero. Other materials keep `tex_anim_frames` metadata stepped by `TextureAnimationPlayer`, without alternates
- GoldSrc render modes for brush entities — each lightstyle shader carries the meta `render_shaders`, `{"mix": Shader, "add": Shader}`: unlit builds of the same texture (animation and alternates included) for a copy of the material to switch to. Per mesh, the `entity_renderamt` (0–1) and `entity_rendercolor` (gamma RGB) instance uniforms fade and tint it, so one copy per material and blend serves every entity
- Water/liquid textures (`!` and `*` prefix) rendered with a turbulent UV-warp shader (sine-wave distortion animated via `TIME`)
- Hull 0 collision (StaticBody3D for worldspawn, AnimatableBody3D for brush entities)
- Clip hull export for exact GoldSrc collision — the compiler's CLIPNODES ride in the baked `bsp_data` blob and every collision body is tagged with the BSP model it stands for, so a physics engine that can trace the hulls (see [GoldSrc Hull Collision](#goldsrc-hull-collision)) does; anything else keeps colliding against the mesh shapes as before
- Water volume extraction as Area3D with ConvexPolygonShape3D
- PVS (Potentially Visible Set) data parsing with RLE decompression — exposed for runtime visibility culling via `VisibilityManager`; a stripped BSP blob (PLANES, VISIBILITY, NODES, CLIPNODES, LEAFS, MODELS only) is baked into each `.scn` as `bsp_data` metadata so `VisibilityManager` can initialize without the original `.bsp`. The blob is still a valid BSP30 file, and one copy serves both the PVS reader and hull collision
- Worldspawn spatial splitting — walks the BSP tree to group faces into spatial clusters, producing separate MeshInstance3D nodes per group for better frustum culling; each group node has `pvs_leaves` metadata (PackedInt32Array) for use with `VisibilityManager.register_leaf_set()`
- Brush entity root nodes are AnimatableBody3D instances — meshes and collision shapes are direct children
- Point entity root nodes are plain Node3D instances, placed at their `origin` and turned by their `angles` (or `angle`): the node's -Z, Godot's forward, points the way the entity faces. Pitch is positive looking down, as GoldSrc's view angles have it, and `angle` -1/-2 is straight up/down, as the engine reads it. `GoldSrcBSP.entity_rotation(entity)` gives the same rotation for an entity dictionary. Brush entities are not turned: their `angles` are a movement direction.
- Entity properties stored as metadata on each node — classname, targetname, origin, angles, and all other key-value pairs are accessible from GDScript via `node.get_meta("entity")`
- Entity lump parsing (key-value dictionaries accessible from GDScript)
- Ambient cube light grid baking — traces rays in 6 directions from a 3D grid through the BSP tree, samples lightmaps at hit points, and outputs slice images for `ImageTexture3D` construction. Includes flood-fill of solid cells to prevent trilinear interpolation artifacts. Provides spatially-varying directional ambient lighting for dynamic models
- Sun fraction — the share of each luxel's light that came from the sky, so a game can turn the sun down (night) and leave the map's own lights alone. hlrad bakes both into style 0; when the `light_environment` has a style of its own the split is exact, otherwise each luxel is re-lit by sun, sky and point-light traces and the weights that best rebuild the real lightmap decide it. Baked only when a `shader_hook` is set. The sun's direct share is split out too, for a game that lights the sun itself: it removes that share and puts a shadowed light where the sun now is (see [Shader Hooks](#shader-hooks)), and the root's `sun` meta gives its direction, colour and brightness. Bound to world materials as `lm_sun` (sky share in r, direct sun in g), handed to the hook's `goldsrc_lightmap` (below) and added to the light grid as `sun_slices`
- Surface below the sky (`bake_surface_below_sky`) — per column, the first surface a trace straight down from the top of the map meets: sky faces pass, worldspawn and `func_water` stop it, doors and platforms don't; and the open air under it, under eaves and through doorways. A heightmap a game can use for where rain lands, what is under a roof, and puddles
- Shader hooks (`shader_hook`) — your own shader code in every BSP shader, for night, weather and the like, without the extension knowing about them. See [Shader Hooks](#shader-hooks)

### MDL Models
- Skeleton3D with full bone hierarchy
- Skinned meshes with per-vertex bone weights
- All animation sequences as AnimationPlayer tracks, and as root metadata `sequences`: one
  `{name, fps, num_frames}` per sequence in the file's order, which a game's sequence numbers
  count in (the AnimationPlayer lists them alphabetically)
- Skin families: the meshes carry family 0, the root `skin_count`, and every skinned
  `MeshInstance3D` `skin_<n>` for each other family, one material per surface (null where the
  surface has no skin). Swap a family in with `set_surface_override_material`
- Turned to face the way the game faces them (90° about Y from the file's axes)
- Chrome and additive material flags
- Configurable scale factor
- Hit boxes as `BoneAttachment3D` + queryable-only `Area3D` on collision layer 10, each carrying
  `hitbox_group` (the file's own `mstudiobbox_t.group` — `1` is the head by Half-Life convention,
  `0` is `HITGROUP_GENERIC`) and `hitbox_bone` (the bone it rides). The group is reported as the
  file states it and never inferred: a model whose boxes are all `0` carries no anatomy, and
  deciding otherwise is the consuming game's call. Both the editor importer and any runtime
  converter bake these into their output, so tag the group in the `.mdl` rather than guessing
  downstream.

### SPR Sprites
- All frame types (single and grouped)
- Texture formats: normal, additive, index-alpha, alpha-test
- Sprite types: parallel, facing-upright, oriented, etc.
- Frame textures and origins accessible individually from GDScript
- `build_scene()` produces a self-animating Sprite3D with a `SpriteAnimationPlayer` child (GDScript node, no C++ dependency at runtime) — exported properties: `fps` (default 10.0), `loop_animation` (default true), `autoplay` (default "default"); non-looping animations auto-hide the sprite on completion. See [Sprite animation](#sprite-animation)

### WAD Textures
- WAD2/WAD3 format support
- Palette-based to RGBA conversion with auto-generated mipmaps
- Case-insensitive texture lookup
- Per-texture caching

## Editor Import Plugins

Drop files into a project and they auto-import:

| Format | Extension | Output | Description |
|--------|-----------|--------|-------------|
| BSP | `.bsp` | `.scn` | PackedScene with meshes, lightmaps, collision |
| MDL | `.mdl` | `.scn` | PackedScene with Skeleton3D, meshes, animations |
| SPR | `.spr` | `.scn` | PackedScene with self-animating Sprite3D and SpriteAnimationPlayer child |
| WAD | `.wad` | `.png` files | Extracts individual textures as PNGs |

All imported scenes contain only standard Godot types (Node3D, MeshInstance3D, ArrayMesh, Skeleton3D, AnimationPlayer, StaticBody3D, AnimatableBody3D, etc.) and do **not** require the GDExtension at runtime.

### BSP Import Options

| Option | Default | Effect |
|--------|---------|--------|
| `scale_factor` | `0.025` | Godot units per GoldSrc unit. |
| `wad_directory` | `""` | Load every `.wad` in this folder. Empty loads the WADs worldspawn declares, looked up beside the `.bsp` and then at `res://`. |
| `fallback_wads` | `""` | Comma-separated WADs searched after the declared ones, for stand-ins for WADs you can't ship. Set it for every map under `[importer_defaults]` in `project.godot`. Missing declared WADs aren't warned about while one loads. |
| `model_directory` | `""` | Base path for entity `model` keys (see below). |
| `shader_lightstyles` | `true` | Composite the four lightmap styles in the world shader, so styles can be animated at runtime. The 64-entry style texture rides in root metadata as `lightstyle_texture` (and `lightstyle_image`). |
| `overbright` | `2.0` | Lightmap multiplier on world materials. GoldSrc's is 2.0. |
| `light_grid_cell_size` | `0.0` | Bake an ambient-cube light grid into root metadata as `light_grid`, for lighting models by position. Cell size in GoldSrc units; `0` skips it. |
| `surface_below_sky_cell_size` | `0.0` | Bake the surface below the sky into root metadata as `surface_below_sky` (see [Shader Hooks](#shader-hooks)). Cell size in GoldSrc units; `0` skips it. |
| `shader_hook` | `""` | A `.gdshaderinc` every shader in the map includes. See [Shader Hooks](#shader-hooks). |

Every imported map's root is also stamped with `pipeline_id`, a hash of the extension's C++
source. Godot re-tests an import only when its source or `.import` file changes, so a rebuilt
extension (or a changed importer) would otherwise leave every map as the old build made it. The
BSP and MDL importers record what built each file in the editor's project metadata, and the
plugin reimports any map or model recorded with something else on editor start and after an
extension hot reload. A project that converts maps and models itself at runtime and never loads
the imported scenes can turn this off with the `goldsrc/import/reimport_on_extension_change`
project setting.

### BSP Entity Model Instantiation

The BSP importer automatically instantiates MDL/SPR scenes for point entities (monsters, props, sprites, etc.). Entity `model` keys are resolved as `res://` + the entity path, mirroring the GoldSrc layout at the project root — so `models/headcrab.mdl` maps to `res://models/headcrab.mdl`. Each model is a child of its entity's node, so it faces the way the mapper turned the entity.

If the asset is not found, a small placeholder `BoxMesh` (0.3 m³) is placed at the entity position so it remains visible in the editor.

**Typical workflow:**
1. Drop your game's `models/` and `sprites/` folders into the project root (`res://`).
2. Godot auto-imports all `.mdl` and `.spr` files.
3. Import your `.bsp` — entities with models/sprites appear in the scene automatically.

### Runtime Conversion

A game that converts maps at runtime instead (downloaded maps, a cache in `user://`) calls the
same `build_scene()` the importer does, so both produce the same scene, less the entity models
the importer adds:

```gdscript
var bsp := GoldSrcBSP.new()
bsp.scale_factor = 0.025
bsp.light_grid_cell_size = 32.0
bsp.load_bsp("res://maps/mymap.bsp")
bsp.load_declared_wads()          # beside the .bsp, then res://; returns any it couldn't find
var root := bsp.build_scene()     # plain Node3D, owners set, metadata on the root

var scene := PackedScene.new()
scene.pack(root)
ResourceSaver.save(scene, "user://maps/mymap.scn")

# Later: was that cached scene built by another build of the extension?
if GoldSrcBSP.scene_pipeline_id(load("user://maps/mymap.scn")) != GoldSrcBSP.get_pipeline_id():
    pass  # rebuild it
```

## Shader Hooks

The map's shaders are plain GoldSrc: texture times lightmap, warped liquid, a cubemap sky. To
change what they draw (night, rain, a lightning flash, a damage tint), point the map at a
`.gdshaderinc` of your own. Every shader the map is built with then includes it, with one of
three defines set, and calls the functions that kind of shader needs:

| Define | Shader | You supply |
|--------|--------|------------|
| `GOLDSRC_HOOK_WORLD` | world and brush-entity surfaces (opaque and `{` alpha-tested) | `vec3 goldsrc_lightmap(vec3 lm, vec2 sun_share, vec3 world_pos)` and `void goldsrc_surface(inout vec3 lit_srgb, inout vec3 albedo, vec3 light, float sun_share, vec3 world_pos, vec3 world_normal, vec3 normal_view, vec3 view)` |
| `GOLDSRC_HOOK_LIQUID` | `!`/`*` textures and `func_water` | `vec3 goldsrc_liquid(vec3 albedo, int liquid_type)` |
| `GOLDSRC_HOOK_SKY` | sky faces | `vec3 goldsrc_sky(vec3 color, vec3 eye_dir)` |

- `goldsrc_lightmap` gets the styled lightmap as stored (gamma, before `overbright`) and
  `sun_share`: in x how much of it came from the sky, sun included, and in y how much straight
  from the sun (the [sun fraction](#bsp-maps); 0 on a map without a `light_environment`). It also
  gets the fragment's world position (for anything that varies over the map, such as cloud
  shadows), and returns the lightmap to use.
- `#define GOLDSRC_LIGHT` in the hook gives the world shader a `light()`, which calls your
  `void goldsrc_light(inout vec3 diffuse, vec3 light_dir, vec3 light_color, float attenuation,
  bool directional, vec3 normal, vec3 albedo, vec3 light, vec3 lit_srgb, vec3 world_pos,
  float overbright)`: `diffuse` is `DIFFUSE_LIGHT`, `light` and `lit_srgb` are as
  `goldsrc_surface` left them, and the rest are `light()`'s own. With it, a hook that takes the
  direct sun out in `goldsrc_lightmap` can add a `DirectionalLight3D` back the way hlrad would
  have, shadows included. What hlrad let block the sun casts shadows: the world, and brush
  entities flagged opaque (`zhlt_lightflags` 2), from both sides (the map's shell faces in, away
  from the sun). Sky and liquid faces and other brush entities cast none.
- `#define GOLDSRC_MATERIAL` in the hook gives each world surface a material of your own: the
  shader calls `void goldsrc_material(vec2 uv, inout vec3 lit_srgb, inout vec3 albedo, vec3 light,
  vec2 light_slope, inout vec3 normal_map, inout float normal_map_depth, inout float roughness,
  inout float metallic, vec3 world_pos, vec3 world_normal)` before `goldsrc_surface`, and writes
  what it leaves in `normal_map`, `normal_map_depth` and `roughness` to `NORMAL_MAP`,
  `NORMAL_MAP_DEPTH` and `ROUGHNESS` (they start flat, 1, 1). The meshes carry tangents along each
  face's texture axes (S, and the binormal toward the texture's top), so a normal map in Godot's
  usual convention lines up with the texture. `light` is as `goldsrc_surface` gets it, and
  `light_slope` is how the lightmap (style 0, gamma) changes over one luxel along S and T: the
  lightmap has no direction, but it brightens toward what lit it. Real-time lights see the normal
  map; the lightmap's light is yours to shade with it, through `lit_srgb`. Each surface is named
  for its texture (`ArrayMesh.surface_get_name`), and the materials are shared per texture, so
  setting a texture's maps as uniforms on its material reaches every face that uses it.
- `#define GOLDSRC_SPECULAR` too (with `GOLDSRC_LIGHT` and `GOLDSRC_MATERIAL`), and `light()` also
  calls `void goldsrc_specular(inout vec3 specular, vec3 light_dir, vec3 view, vec3 normal,
  vec3 light_color, float attenuation, bool directional, vec3 albedo, float roughness,
  float metallic, vec3 world_pos)`, with `SPECULAR_LIGHT` and `metallic` as `goldsrc_material`
  left it. `METALLIC` itself stays 0: Godot would take it off the real-time diffuse light, and the
  lightmap's half of the light would keep it.
- `#define GOLDSRC_RELIEF` and the shader first calls `void goldsrc_relief(inout vec2 uv,
  vec3 view_tangent, vec2 uv_dx, vec2 uv_dy, float uv_per_unit)`, and reads the texture (and gives
  `goldsrc_material`) the UV it leaves: parallax, a joint's far side hidden behind the stone in
  front of it. `view_tangent` points to the eye in the tangent frame above (S, toward the
  texture's top, out of the face); `uv_dx` and `uv_dy` are the UV's screen derivatives, for
  `textureGrad` in a loop; `uv_per_unit` is how far the UV moves for one map unit (after
  `scale_factor`). The lightmap keeps its own UV.
- `#define GOLDSRC_EDGES` and, after `goldsrc_material`, the shader calls
  `void goldsrc_edges(vec4 edge0, vec4 edge1, vec4 edge2, vec4 edge3, inout vec3 lit_srgb,
  inout vec3 albedo, inout vec3 normal, float sun_share, vec3 world_pos, vec3 world_normal)`,
  for what happens where faces meet: rounded corners, shade in an inside corner, rain run off a
  wall's top. The edges come from `GoldSrcEdges.annotate(map_root, reach)`, which the game runs
  on the map once it is in the tree: it finds where the faces meet at an angle (faces the compiler
  split but that lie in one plane are one, and a T-junction still counts), and gives every world
  triangle its nearest four such edges within `reach`, in the mesh's `CUSTOM0`..`CUSTOM3`. Each
  `edgeN` has in `xyz` the edge's outward direction in the face's plane, in world space, times
  the angle the surface turns there (radians; 0 is an empty slot), and in `w` the distance from
  the edge, negative where the corner is an inside one. `normal` starts as the world normal and
  is the shader's `NORMAL` after (the normal map then applies on top of it). Without `annotate`
  the slots are empty. `annotate` also leaves every edge on the map root as the meta
  `goldsrc_edges`, for placing things along them (see `src/nodes/goldsrc_edges.h`). Sky faces get
  no slots, but a wall that meets one has its edge there.
  Three more `GoldSrcEdges` calls go with it. `bevel(map_root, width)` rounds the outside corners
  in the drawn meshes for real (not the collision, which comes from the BSP's hulls): each face's
  edge moves in by `width` and a round, half in each face's texture and lightmap, fills the gap.
  A corner whose round would leave a crack (the faces around it no longer meeting it) stays sharp.
  Run it before `annotate`. `find(map_root)` returns the same edges `annotate` leaves in the meta
  without touching the meshes, so a game can keep the corners as the mapper made them before
  `bevel` turns each into a few shallow ones. `light(map_root, points, normals)` returns the baked
  light (lightmap × `overbright`, gamma) and sky share where each point lies, for things a game
  adds to the map that should sit in its light.
- `goldsrc_surface` runs last. `lit_srgb` is what the surface shows, texture × lightmap in gamma
  space, clamped to 1; `albedo` is what Godot's real-time lights see. `light` is the light
  `lit_srgb` was made with (lightmap × `overbright`, gamma, unclamped), for drawing something
  else lit as the surface is: snow over it, say. Dividing it back out of `lit_srgb` loses it
  where the texture is dark or the product clamps. `sun_share` is the one `goldsrc_lightmap`
  got, for treating the sky's part of that light apart from the lamps'. `world_pos` and
  `world_normal` are world space; `normal_view`/`view` are the fragment's `NORMAL` and `VIEW`.
- `goldsrc_liquid` gets the liquid's final colour and its kind: 0 water, 1 slime, 2 lava.
- `goldsrc_sky` gets the cubemap colour along `eye_dir` (world space).

Your uniforms go in the same file, inside the right `#ifdef`, and you set them on the map's
materials like any other. A minimal hook that turns the sun down and leaves the map's own lights
burning:

```glsl
// res://shaders/night.gdshaderinc
#ifdef GOLDSRC_HOOK_WORLD
uniform vec3 sky_light = vec3(1.0);  // linear multiplier on the sky's part of the light

vec3 goldsrc_lightmap(vec3 lm, vec2 sun_share, vec3 world_pos) {
	// The lightmap holds pow(light, 0.55), so the multiplier goes through the same curve.
	return lm * pow(max(mix(vec3(1.0), sky_light, sun_share.x), vec3(0.0)), vec3(0.55));
}

void goldsrc_surface(inout vec3 lit_srgb, inout vec3 albedo, vec3 light, float sun_share,
		vec3 world_pos, vec3 world_normal, vec3 normal_view, vec3 view) {}
#endif

#ifdef GOLDSRC_HOOK_LIQUID
vec3 goldsrc_liquid(vec3 albedo, int liquid_type) { return albedo; }
#endif

#ifdef GOLDSRC_HOOK_SKY
vec3 goldsrc_sky(vec3 color, vec3 eye_dir) { return color; }
#endif
```

Point a map at it with the importer's `shader_hook` option, or `bsp.shader_hook` before
`build_scene()` when converting at runtime. Then drive it from GDScript:

```gdscript
func set_night(map: Node, amount: float) -> void:
	var moon := Vector3(0.12, 0.14, 0.24)
	for mi in map.find_children("*", "MeshInstance3D", true, false):
		if mi.mesh == null:
			continue
		for i in mi.mesh.get_surface_count():
			var mat := mi.mesh.surface_get_material(i) as ShaderMaterial
			if mat:
				mat.set_shader_parameter("sky_light", Vector3.ONE.lerp(moon, amount))
```

The materials are shared per texture, so that sets each once however many surfaces use it. A
material whose shader doesn't declare the uniform ignores it.

For weather, `bake_surface_below_sky(cell_size)` (or the importer's `surface_below_sky_cell_size`)
gives a heightmap of the first surface under the sky, where rain lands, as root metadata
`surface_below_sky`: `image` (an `FORMAT_RF` image of heights in Godot units), `origin` (its
max-X/min-Z corner in world space), `size` (its world extent on X/Z) and `top` (the map's
ceiling). A point is under open sky when its height is above the surface's at its column:

```glsl
vec2 uv = vec2((below_sky_origin.x - p.x) / below_sky_size.x, (p.z - below_sky_origin.z) / below_sky_size.y);
bool open_to_sky = p.y > textureLod(below_sky, uv, 0.0).r - 0.1;
```

It also has `under`, an `FORMAT_RGBAF` image laid out the same: the open air beneath the
surface in each column, as the underside of the roof (R) and the ground below it (G), or both
`-1e6` where there is none (open ground, a wall, a pillar). That is what wind blows rain in
through, under eaves, through doorways and windows into a sealed room. A cell counts as solid
when its middle or two of its corners are, so walls thinner than a cell are kept. B is the share
of the cell at its height and A the height of the highest surface on the rest, measured where a
roof's edge crosses the cell (B is 1 elsewhere): blending them lets a wet edge run along the roof's
edge at any angle rather than stepping cell by cell.

**The example.** `examples/shader_hook/` is a working one: `hook.gdshaderinc` does night, wet
ground under open sky, dimmed liquids and a sky flash, and the demo map imports with it. Open
`demo.tscn` and drag the `night`, `wetness` and `lightning` sliders on its root; `demo.gd` sets the
uniforms and the map changes in the editor viewport. (The demo ships without its WADs, so the
textures are placeholders; the lighting still shows.)

**What to know:**
- The include is resolved when a shader compiles, at load, not when the map converts. Editing
  the file needs no reimport; renaming it or changing what it defines does, since the path and
  the calls are baked into the map.
- Every shader in the map compiles your code, so an error in it breaks all of them at load.
  Check the output for shader errors after changing it.
- A hook has to define every function its kind calls, even as a pass-through. Uniforms are per
  kind, so declare one in each `#ifdef` that uses it (the example's `sky_light` is in all three).
- Unset, nothing is included and the shaders are exactly as before.

## PVS Runtime Visibility Culling

### Concept

BSP maps are divided into convex regions called *leaves*. During map compilation, the compiler precomputes which leaves can see each other — the Potentially Visible Set (PVS) — stored as a run-length–encoded bitfield. Knowing an observer's current leaf lets you look up the full set of visible leaves in O(1) with no raycasting.

`VisibilityManager` wraps this data with two abstractions:

- **Observers** — viewpoints (camera or network peers) whose PVS is cached and updated lazily: the PVS bitfield is only recomputed when the observer crosses a BSP leaf boundary. Positions within the same leaf reuse the cached result at no cost.
- **Leaf sets** — sets of BSP leaves that represent a tracked object, either derived from an AABB pushed through the BSP tree (for moving entities) or pre-baked from import metadata (for static mesh groups). Visibility is a single bitset scan across the leaf set.

### Data Flow

```
.bsp import
    └─ BSP importer strips the tree lumps (PLANES, VISIBILITY, NODES, CLIPNODES, LEAFS,
       MODELS) and bakes them into .scn as bsp_data metadata on the root node
           └─ runtime: setup_from_data(bsp_data, scale_factor)
                  └─ VisibilityManager ready — no .bsp file needed at runtime
```

The `bsp_data` blob is written by `build_scene()`, so every converted map carries it. Retrieve it from the instantiated map scene:

```gdscript
var pvs_blob: PackedByteArray = map_root.get_meta("bsp_data", PackedByteArray())
var leaf_count = vm.setup_from_data(pvs_blob, 0.025)
if leaf_count == 0:
    push_error("PVS setup failed — bsp_data missing or corrupt")
```

### Use Case 1: Rendering Culling

The BSP importer groups worldspawn faces into spatial clusters and emits a separate `MeshInstance3D` per group. Each group node has `pvs_leaves` metadata (a `PackedInt32Array`) stamped by the builder. Register these as leaf sets once on map load, then cull per-frame.

```gdscript
var vm: VisibilityManager
var cam_handle: int
var mesh_leaf_sets: Dictionary  # MeshInstance3D -> leaf_set handle

func _ready() -> void:
    vm = VisibilityManager.new()
    add_child(vm)

    var pvs_blob = map_root.get_meta("bsp_data", PackedByteArray())
    if vm.setup_from_data(pvs_blob, 0.025) == 0:
        return

    cam_handle = vm.add_observer(0, camera.global_position)

    for mesh_node in map_root.find_children("*", "MeshInstance3D", true, false):
        if mesh_node.has_meta("pvs_leaves"):
            var leaves: PackedInt32Array = mesh_node.get_meta("pvs_leaves")
            mesh_leaf_sets[mesh_node] = vm.register_leaf_set(leaves)

func _process(_delta: float) -> void:
    vm.update_observer_position(cam_handle, camera.global_position)
    for mesh_node in mesh_leaf_sets:
        var handle: int = mesh_leaf_sets[mesh_node]
        mesh_node.visible = vm.is_leaf_set_visible_to_observer(handle, cam_handle)
```

### Use Case 2: Network Entity Culling

On a multiplayer server, give each connected peer its own observer. Skip sending entity updates to peers whose PVS doesn't cover the entity's leaves.

```gdscript
var vm: VisibilityManager
var peer_handles: Dictionary   # peer_id -> observer handle
var entity_handles: Dictionary # node -> entity handle

func _ready() -> void:
    vm = VisibilityManager.new()
    add_child(vm)
    var pvs_blob = map_root.get_meta("bsp_data", PackedByteArray())
    vm.setup_from_data(pvs_blob, 0.025)

func on_peer_connected(peer_id: int, initial_pos: Vector3) -> void:
    peer_handles[peer_id] = vm.add_observer(peer_id, initial_pos)

func on_peer_disconnected(peer_id: int) -> void:
    vm.remove_observer(peer_handles[peer_id])
    peer_handles.erase(peer_id)

func on_peer_moved(peer_id: int, pos: Vector3) -> void:
    vm.update_observer_position(peer_handles[peer_id], pos)

func register_game_entity(node: Node3D) -> void:
    entity_handles[node] = vm.register_entity(node.get_aabb())

func on_entity_moved(node: Node3D) -> void:
    vm.update_entity_aabb(entity_handles[node], node.get_aabb())

func send_updates_to_peer(peer_id: int) -> void:
    var obs = peer_handles.get(peer_id, -1)
    if obs == -1:
        return
    for node in entity_handles:
        if vm.is_entity_visible_to_observer(entity_handles[node], obs):
            send_entity_update(peer_id, node)
```

For a one-shot sound, filter by the PAS (Potentially Audible Set) instead, as GoldSrc did for every sound and `MSG_PAS` message: `vm.is_position_audible_to_observer(sound_pos, obs)` is true when the observer's leaf is in the PVS of any leaf visible from the sound's leaf. Each leaf's PAS row is built the first time a sound comes from it. A sound in solid or outside the map, an unknown observer, or no map at all counts as audible.

### Handle Lifetime

All handles are stable integers until the matching `remove_observer` / `unregister_entity` / `unregister_leaf_set` call. Handles from removed entries are recycled internally — do not use a handle after removal.

Call `teardown()` (or free the node) when unloading a map. All registered observers, entities, and leaf sets are released automatically.

## GoldSrc Hull Collision

### Concept

The mesh collision this importer builds (trimesh for worldspawn, convex shapes for brush
entities) approximates the map. GoldSrc itself never collided against the faces: the map
compiler expanded every brush by each of four fixed box sizes and wrote the results as
separate BSP trees — the *clip hulls* — so a trace is a plane-by-plane tree descent with
exact normals. That is where Half-Life's 18-unit step-up, its wall sliding, and its
"am I stuck?" answers come from, and it is what a mesh collider cannot reproduce.

Those trees are in the file, so the importer ships them. Two pieces:

- The **CLIPNODES lump** rides in the stripped `bsp_data` blob on the scene root, next
  to the PVS lumps. One blob serves both readers, and it stays a valid BSP30 file.
- Each **collision body is tagged** with the BSP model it stands for, so a consumer knows
  which tree to descend.

This is purely additive. The mesh shapes are still built and still there; a physics engine
that ignores the metadata — including stock Godot Physics — collides against exactly what
it always did.

### Metadata Contract

This table is the whole contract: hop-godot reads exactly this, and any other engine that
wants the hulls can.

| Where | Key | Type | Meaning |
|---|---|---|---|
| Scene root | `bsp_data` | `PackedByteArray` | The stripped BSP: PLANES, VISIBILITY, NODES, CLIPNODES, LEAFS and MODELS, still a valid BSP30 file. Written once per map: it is ~800 KB on a mid-size map and a map has hundreds of brush entities, so it is never copied per body — a consumer walks up the tree from a body to find it. |
| Collision body | `bsp_model` | `int` | BSP model index whose hulls this body's shapes stand for (0 = worldspawn, 1+ = brush entities). |
| Collision body | `bsp_scale` | `float` | Godot units per GoldSrc unit, i.e. the importer's `scale_factor`. Always written. A consumer must not assume a default: a wrong scale traces the map at the wrong size. |
| Collision body | `bsp_blocking` | `int` | Optional. Bitmask over `-contents` (`CONTENTS_SOLID = -2` → bit 2) of what should stop a trace. Omitted means solid-only. Only the sky body sets it, to `1 << -CONTENTS_SKY`: the compiler writes sky as solid in the clip hulls, so sky blocks players there while staying passable in hull 0 — the same split as the mesh path's separate sky collision layer. |

### Enabling it

Nothing to enable on this side — importing (or reconverting) a `.bsp` writes the blob and
the tags. **Maps imported before this feature must be reimported**; without `bsp_data` a
consumer silently falls back to the mesh shapes.

The consumer side is [hop-godot](https://github.com/alanfischer/hop-godot), which traces
the hulls whenever it finds this metadata:

1. Build and install the `hop-physics` addon, then select **Hop Physics** under
   **Project Settings > Physics > 3D > Physics Engine** and restart.
2. Load a reimported map. Hull tracing is on by default; hop prints
   `[Hop] BSP hull collision active for <map>` once per map when it picks the blob up.
3. To turn it off — to A/B it against the mesh colliders, or on a build with no hull
   support — either set `HOP_NO_BSP_HULLS=1` in the environment (boot default only) or
   call `PhysicsServer3D.set_bsp_hulls_enabled(false)` at runtime.

See hop-godot's README for hull selection, the runtime toggle, and its own fallback rules.

## Related projects

Part of a set of Godot 4 libraries for GoldSrc-style games:

- **goldsrc-godot**: BSP/MDL/SPR/WAD loading, PVS, hull data
- [hop-godot](https://github.com/alanfischer/hop-godot): hop physics as a `PhysicsServer3D` backend, with BSP hull traces
- [pmove-godot](https://github.com/alanfischer/pmove-godot): GoldSrc player movement and client prediction
- [goldnet-godot](https://github.com/alanfischer/goldnet-godot): snapshot replication behind Godot's `MultiplayerAPI`

## Building

Requires CMake 3.22+ and a C++17 compiler.

```bash
git clone --recursive https://github.com/alanfischer/goldsrc-godot.git
cd goldsrc-godot
mkdir build && cd build
cmake ..
make -j8
```

The compiled library goes to `addons/goldsrc/bin/`. Open the project in Godot and enable the GoldSrc plugin under Project Settings > Plugins.

## GDScript API

### GoldSrcBSP

```gdscript
var bsp = GoldSrcBSP.new()
bsp.scale_factor = 0.025

var wad = GoldSrcWAD.new()
wad.load_wad("textures.wad")
bsp.add_wad(wad)

bsp.load_bsp("map.bsp")

# GoldSrcBSP is a RefCounted loader: it frees itself, and nothing it builds keeps it.
# build_scene() returns the map as a plain, owned Node3D to add or to pack and save (see
# Runtime Conversion), with the root metadata (bsp_data, pipeline_id, lightstyles,
# light_grid) on it. Once per load: load again for another scene.
var root = bsp.build_scene()
bsp.overbright = 2.0                   # lightmap multiplier on world materials (default 2.0)
bsp.light_grid_cell_size = 32.0        # bake light_grid; 0 (default) skips it
bsp.shader_hook = "res://shaders/my_hook.gdshaderinc"  # see Shader Hooks; "" (default) for none
var missing = bsp.load_declared_wads(["res://wads"])  # worldspawn's WADs; returns those not found
var pipeline = GoldSrcBSP.scene_pipeline_id(packed_scene)  # "" before the stamp existed

# Entity data is on the scene's nodes as metadata:
for child in root.get_children():
    if child.has_meta("entity"):
        var ent = child.get_meta("entity")  # Dictionary
        print(ent.get("classname", ""))
        print(ent.get("targetname", ""))

# Or get raw entity dictionaries:
var entities = bsp.get_entities()  # Array of Dictionaries

# PVS query API (useful for runtime visibility culling)
var leaf_count = bsp.get_leaf_count()                  # total BSP leaf count
var leaf = bsp.point_to_leaf(Vector3(0, 0, 0))         # leaf index for a world position
var visible_leaves = bsp.get_leaf_pvs(leaf)            # PackedInt32Array of PVS-visible leaf indices
var aabb_leaves = bsp.get_leaves_in_aabb(my_aabb)      # PackedInt32Array of leaves touching an AABB

# Export a stripped BSP blob (PLANES, VISIBILITY, NODES, CLIPNODES, LEAFS, MODELS only).
# Still a valid BSP30 file. Embed it in .scn metadata as "bsp_data" so VisibilityManager
# (PVS) and hull collision can both initialize without the .bsp.
var bsp_blob: PackedByteArray = bsp.get_bsp_blob()
# get_pvs_blob() is a deprecated alias for the same call.

# build_scene() already parks this blob on the root, so prefer reading it back —
# PackedByteArray is copy-on-write, so this is a refcount rather than a second copy.
var same_blob: PackedByteArray = root.get_meta("bsp_data", PackedByteArray())

# Load a stripped blob for PVS/hull queries (no WADs or build_scene needed)
bsp.load_bsp_from_data(bsp_blob)

# Bake ambient cube light grid (after build_scene, for sun_slices)
var grid = bsp.bake_light_grid(32.0)  # cell size in GoldSrc units
# Returns Dictionary with:
#   grid_origin: Vector3 — world-space origin in Godot coords
#   grid_dims: Vector3i — grid dimensions in Godot coords (X, Y, Z)
#   cell_size: float — cell size in Godot units
#   dir_slices: Array of 6 Arrays of Images — one per axis direction
#     (+X, -X, +Y, -Y, +Z, -Z), each array contains depth-slice Images
#     for ImageTexture3D construction
#   sun_slices: Array of RG8 Images — the sky's share of each cell's light in r, and in g
#     whether the sun reached the cell (only with a shader_hook, on maps with a
#     light_environment)
#   sun_color: the direct sun as the faces took it (gamma), by each face's alignment with the
#     root "sun" meta's dir, where g says it reached

# The first surface under the sky, per column (see Shader Hooks)
var below_sky = bsp.bake_surface_below_sky(16.0)  # cell size in GoldSrc units
# Returns Dictionary with image (FORMAT_RF heights), origin (max-X/min-Z corner), size, top,
# under (FORMAT_RGF: the open air beneath the surface)
```

### VisibilityManager

BSP PVS-based runtime visibility culling. See [PVS Runtime Visibility Culling](#pvs-runtime-visibility-culling) for end-to-end examples.

```gdscript
var vm = VisibilityManager.new()
add_child(vm)

# Preferred: initialize from bsp_data metadata baked into the .scn at import time.
# No .bsp file required at runtime.
var pvs_blob: PackedByteArray = map_root.get_meta("bsp_data", PackedByteArray())
var leaf_count = vm.setup_from_data(pvs_blob, 0.025)  # returns leaf count; 0 = failure

# Alternative: load directly from a .bsp file (no WADs or mesh build needed)
var leaf_count = vm.setup("maps/mymap.bsp", 0.025)

# Observers — a viewpoint with a cached PVS bitfield (one bool per BSP leaf).
# PVS is recomputed only when the observer crosses a BSP leaf boundary.
# peer_id=0 is conventional for the local camera; use the multiplayer peer ID for remote players.
var cam_handle = vm.add_observer(0, camera.global_position)
vm.update_observer_position(cam_handle, camera.global_position)

# Entities — tracked by world-space AABB; leaf set recomputes when AABB changes.
var ent_handle = vm.register_entity(my_node.get_aabb())
vm.update_entity_aabb(ent_handle, my_node.get_aabb())
var visible = vm.is_entity_visible_to_observer(ent_handle, cam_handle)

# Leaf sets — for pre-baked leaf arrays (worldspawn spatial groups from pvs_leaves metadata).
# The leaf set never changes after registration.
var set_handle = vm.register_leaf_set(packed_int32_leaves)
var ls_visible = vm.is_leaf_set_visible_to_observer(set_handle, cam_handle)

# Point queries
var leaf_vis = vm.is_leaf_visible_to_observer(leaf_index, cam_handle)
var pos_vis  = vm.is_position_visible_to_observer(some_pos, cam_handle)

# Cleanup — or call teardown() / free the node to release everything at once.
vm.remove_observer(cam_handle)
vm.unregister_entity(ent_handle)
vm.unregister_leaf_set(set_handle)
vm.teardown()
```

### GoldSrcMDL

```gdscript
var mdl = GoldSrcMDL.new()     # a RefCounted loader, like GoldSrcBSP
mdl.scale_factor = 0.025
mdl.load_mdl("model.mdl")
var model = mdl.build_scene()  # plain, owned Node3D; once per load

print(mdl.get_sequence_count())    # Number of animations
print(mdl.get_sequence_name(0))    # First animation name
print(mdl.get_bone_count())        # Number of bones
```

### GoldSrcSPR

```gdscript
var spr = GoldSrcSPR.new()
spr.load_spr("sprite.spr")

var frame_count = spr.get_frame_count()
var texture = spr.get_frame_texture(0)  # ImageTexture
var origin = spr.get_frame_origin(0)    # Vector2i — up/left extent from entity position
var spr_type = spr.get_type()           # SPR_VP_PARALLEL, etc.

# Build a self-animating Sprite3D scene (no C++ dependency at runtime):
var sprite = spr.build_scene()          # Sprite3D with SpriteAnimationPlayer child
# Override animation properties before adding to tree:
var sap = sprite.get_node("SpriteAnimationPlayer")
sap.fps = 20.0
sap.loop_animation = false
# Frames and origins are stored as metadata on the Sprite3D:
#   sprite.get_meta("tex_anim_frames")   # Array[ImageTexture]
#   sprite.get_meta("tex_anim_origins")  # Array of [ox, oy] pairs
```

#### Sprite animation

The frames sit on one `Texture2DArray`, and the sprite's material picks the layer from two
instance uniforms on the Sprite3D: `fps` (nonzero runs the shader clock, looping, at no
per-frame cost) and `frame` (the layer shown while `fps` is 0). Sprites share one material per
look (billboard, blend, fog), whatever their rate. The `SpriteAnimationPlayer` builds the array
and puts that material on the sprite as it enters the tree; it is not an `AnimationPlayer`, but
has the same `play`/`pause`/`stop`/`seek` calls and signals. `restyle()` changes the look, and
`unique_material()` gives the sprite a material of its own for `render_priority` or the `albedo`
tint uniform.

To drive a sprite with a real `AnimationPlayer` instead, use the `AnimationLibrary` in the
sprite's `animation_library` meta. Its tracks are relative to the sprite, so add the player as
the sprite's child, leave the `SpriteAnimationPlayer` in place (it still owns the material) with
`autoplay` cleared, and:

```gdscript
var player := AnimationPlayer.new()
sprite.add_child(player)
player.add_animation_library(&"", sprite.get_meta(&"animation_library"))
player.play(&"loop")   # or &"once"
```

- `loop` sets `fps` and ends at once: the GPU loops for free, so the player reports the animation
  finished while the sprite keeps looping, and `speed_scale` or a pause has no effect on it.
- `once` steps `frame` through every frame, then hides the sprite; it costs a player update per
  frame while it runs, and follows `speed_scale`.
- Both are baked at the importer's `animation_fps`. For another loop rate, set the `fps` instance
  uniform yourself.

To swap textures per frame the old way, remove the `SpriteAnimationPlayer`: the sprite is then a
plain Sprite3D (frame 0, billboarded as the SPR says) and `tex_anim_frames` / `tex_anim_origins`
give each frame's texture and offset.

### GoldSrcWAD

```gdscript
var wad = GoldSrcWAD.new()
wad.load_wad("textures.wad")

var names = wad.get_texture_names()     # PackedStringArray
var tex = wad.get_texture("concrete1")  # ImageTexture
```

## Coordinate System

GoldSrc uses Z-up; Godot uses Y-up. The plugin converts automatically:
- Positions: `(x, y, z)` &rarr; `(-x * scale, z * scale, y * scale)`
- Quaternions: conjugation by -90&deg; X rotation

Default scale factor is `0.025` (1 GoldSrc unit = 0.025 Godot units).

## License

MIT — see [LICENSE](LICENSE).
