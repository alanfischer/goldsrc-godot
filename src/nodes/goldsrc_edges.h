#pragma once

#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_color_array.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>

// Where a map's faces meet: for a game's shader hook (GOLDSRC_EDGES), each world triangle learns the
// nearest few real edges of the flat region it lies in, a corner it shares with a face at an angle,
// so a shader can round a wall's corners, shade into a room's inside corners or run grime off a
// wall's top. Faces split by the compiler but lying in one plane are one region: their seams are not
// edges. A T-junction counts (an edge touches the faces along any part of its length).
//
// annotate() runs on a built map, in the tree, at load: it replaces each world mesh with a copy
// carrying CUSTOM0..3, four slots of
//     xyz: the edge's outward direction in the face's plane, in the mesh's own space, times the angle
//          the surface turns there (radians, 0 = no edge in this slot)
//     w:   the distance from the edge's line (map units after scale), positive where the corner
//          is convex (the face's edge stands out) and negative where it is concave (another face
//          rises from it)
// nearest first. Only edges within `reach` of a triangle are kept. Liquid surfaces are left out, and
// so are faces that meet back to back. Sky faces are left as they are, but a wall that meets one
// (a wall the mapper capped with sky) has an edge there. Returns how many surfaces it annotated, and leaves
// the edges themselves on the root as the meta "goldsrc_edges": {a, b, inward, normal, other_normal
// (PackedVector3Array, global), kind (PackedInt32Array, 1 convex, -1 concave), texture
// and other_texture (PackedStringArray, the face's and the one across)}, each edge once
// from each side.
class GoldSrcEdges : public godot::RefCounted {
	GDCLASS(GoldSrcEdges, godot::RefCounted)

protected:
	static void _bind_methods();

public:
	static int annotate(godot::Node *root, float reach);
	// bevel() rounds a map's outside corners for real: where two faces meet at a convex edge
	// (between about 35 and 145 degrees, both lit world faces, neither see-through, liquid, sky or a
	// tool texture), each face's edge moves in by width (less on a narrow face), sliding along the
	// face's other edges so the faces around it still meet it, and a round, half laid in each face's
	// texture and lightmap, fills the gap. A round's end is capped where it stands on a face the
	// compiler cut to the old corner (a floor under a pillar), and where three meet a fan closes the
	// hole. Before it writes anything it checks the result for cracks (edges nothing closes that
	// weren't open before) and leaves those corners sharp. Run it before annotate(). Returns how many
	// edge segments it rounded, and leaves {strips, corners, width} in root's "goldsrc_bevel" meta.
	static int bevel(godot::Node *root, float width);
	// find() is the same edges annotate() leaves in "goldsrc_edges", without touching the meshes:
	// read it before bevel() to keep the corners as the mapper made them.
	static godot::Dictionary find(godot::Node *root);
	// light() is the map's baked light where it falls on a few points: for each point and normal,
	// the nearest world face within about two metres that faces the same way. The first half of the
	// result is its lightmap (style 0, gamma, times the overbright) as rgb; the second half, at
	// points.size() + i, its lm_sun shares (r the sky's, sun included; g the direct sun's) and in
	// alpha 1 where a face was found, -1 where none was. For things the game adds to a map that should
	// sit in its light.
	static godot::PackedColorArray light(godot::Node *root, const godot::PackedVector3Array &points,
			const godot::PackedVector3Array &normals);
};
