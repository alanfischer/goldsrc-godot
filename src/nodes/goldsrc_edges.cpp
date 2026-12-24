#include "goldsrc_edges.h"

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/material.hpp>
#include <godot_cpp/classes/mesh.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numeric>
#include <unordered_map>
#include <vector>

using namespace godot;

namespace {

// A world triangle, in the map root's space (global), and where its corners live in its surface.
struct Tri {
	Vector3 p[3];
	Vector3 n;
	int surf = 0;  // index into Surf list
	int corner[3] = { 0, 0, 0 };  // the surface's vertex index for each corner
};

// One mesh surface being annotated.
struct Surf {
	MeshInstance3D *mi = nullptr;
	Ref<ArrayMesh> mesh;
	int surface = 0;
	Transform3D xform;  // mesh -> global
	bool output = true;  // false: the sky's, there only to say where a wall's top meets it
};

// An edge (tri's corner k to corner k+1) and what lies across it.
struct Edge {
	int tri = 0;
	int k = 0;
	int kind = 0;  // 0 none (open, or inside a region), 1 convex, -1 concave
	float angle = 0.0f;
	Vector3 other_n;  // the face across the edge
	int other_tri = -1;
	Vector3 a, b, dir;
	float len = 0.0f;
};

// Union-find over triangles: the flat regions.
struct Regions {
	std::vector<int> parent;
	explicit Regions(int n) : parent(n) { std::iota(parent.begin(), parent.end(), 0); }
	int find(int i) {
		while (parent[i] != i) {
			parent[i] = parent[parent[i]];
			i = parent[i];
		}
		return i;
	}
	void join(int a, int b) { parent[find(a)] = find(b); }
};

int64_t cell_key(int x, int y, int z) {
	return ((int64_t)(x & 0x1FFFFF) << 42) | ((int64_t)(y & 0x1FFFFF) << 21) | (int64_t)(z & 0x1FFFFF);
}

bool skip_instance(MeshInstance3D *mi) {
	return mi->has_meta("is_water_surface") || mi->get_mesh().is_null();
}

void collect(Node *node, std::vector<MeshInstance3D *> &out) {
	if (MeshInstance3D *mi = Object::cast_to<MeshInstance3D>(node)) {
		if (!skip_instance(mi)) out.push_back(mi);
	}
	for (int i = 0; i < node->get_child_count(); i++) {
		collect(node->get_child(i), out);
	}
}

template <typename T>
T deindex(const T &src, const PackedInt32Array &idx, int stride) {
	T out;
	out.resize(idx.size() * stride);
	for (int i = 0; i < idx.size(); i++) {
		for (int s = 0; s < stride; s++) out.set(i * stride + s, src[idx[i] * stride + s]);
	}
	return out;
}

} // namespace

void GoldSrcEdges::_bind_methods() {
	ClassDB::bind_static_method("GoldSrcEdges", D_METHOD("annotate", "root", "reach"), &GoldSrcEdges::annotate);
}

int GoldSrcEdges::annotate(Node *root, float reach) {
	ERR_FAIL_NULL_V(root, 0);
	ERR_FAIL_COND_V_MSG(!root->is_inside_tree(), 0, "GoldSrcEdges.annotate: the map must be in the tree.");

	std::vector<MeshInstance3D *> instances;
	collect(root, instances);

	std::vector<Surf> surfs;
	std::vector<Tri> tris;
	std::vector<Array> surf_arrays;
	std::unordered_map<uint64_t, bool> seen_mesh;
	for (MeshInstance3D *mi : instances) {
		Ref<ArrayMesh> mesh = mi->get_mesh();
		if (mesh.is_null()) continue;
		// A mesh drawn twice (water's depth twin) is annotated once; world meshes are not shared.
		if (seen_mesh.count(mesh->get_instance_id())) continue;
		seen_mesh[mesh->get_instance_id()] = true;
		Transform3D xform = mi->get_global_transform();
		// A wall whose top the mapper capped with sky still has an edge there: the sky's faces are
		// read for where they meet the walls, and left as they are.
		const bool sky = mi->has_meta("is_sky_surface");
		for (int s = 0; s < mesh->get_surface_count(); s++) {
			if (mesh->surface_get_primitive_type(s) != Mesh::PRIMITIVE_TRIANGLES) continue;
			Array arrays = mesh->surface_get_arrays(s);
			// World faces carry the lightmap's UV2; anything else is not a lit brush face.
			if (!sky && arrays[Mesh::ARRAY_TEX_UV2].get_type() == Variant::NIL) continue;
			PackedVector3Array verts = arrays[Mesh::ARRAY_VERTEX];
			PackedInt32Array idx = arrays[Mesh::ARRAY_INDEX];
			if (idx.is_empty()) {
				idx.resize(verts.size());
				for (int i = 0; i < verts.size(); i++) idx.set(i, i);
			}
			Surf sf;
			sf.mi = mi;
			sf.mesh = mesh;
			sf.surface = s;
			sf.xform = xform;
			sf.output = !sky;
			int si = (int)surfs.size();
			surfs.push_back(sf);
			surf_arrays.push_back(arrays);
			for (int i = 0; i + 2 < idx.size(); i += 3) {
				Tri t;
				t.surf = si;
				for (int c = 0; c < 3; c++) {
					t.corner[c] = i + c;  // corners index the de-indexed arrays written below
					t.p[c] = xform.xform(verts[idx[i + c]]);
				}
				// Godot's front faces wind clockwise, so the face's normal is this way round.
				Vector3 n = (t.p[2] - t.p[0]).cross(t.p[1] - t.p[0]);
				if (n.length_squared() < 1e-14f) continue;
				t.n = n.normalized();
				tris.push_back(t);
			}
		}
	}
	if (tris.empty()) return 0;

	// Edges, hashed by the cells their bounds cross.
	std::vector<Edge> edges;
	edges.reserve(tris.size() * 3);
	for (int t = 0; t < (int)tris.size(); t++) {
		for (int k = 0; k < 3; k++) {
			Edge e;
			e.tri = t;
			e.k = k;
			e.a = tris[t].p[k];
			e.b = tris[t].p[(k + 1) % 3];
			e.len = e.a.distance_to(e.b);
			if (e.len < 1e-5f) continue;
			e.dir = (e.b - e.a) / e.len;
			edges.push_back(e);
		}
	}
	AABB bounds(tris[0].p[0], Vector3());
	for (const Tri &t : tris) {
		for (int c = 0; c < 3; c++) bounds.expand_to(t.p[c]);
	}
	const float cell = MAX(bounds.get_longest_axis_size() / 256.0f, 0.25f);
	// BSP vertices are rounded by the compiler: a face's edge and its neighbour's can be a few
	// millimetres apart even where they meet.
	const float eps_line = MAX(cell * 0.012f, 1e-3f);
	std::unordered_map<int64_t, std::vector<int>> grid;
	auto cells_of = [&](const Edge &e, auto &&fn) {
		Vector3 lo = e.a.min(e.b) - bounds.position, hi = e.a.max(e.b) - bounds.position;
		int x0 = (int)std::floor((lo.x - eps_line) / cell), x1 = (int)std::floor((hi.x + eps_line) / cell);
		int y0 = (int)std::floor((lo.y - eps_line) / cell), y1 = (int)std::floor((hi.y + eps_line) / cell);
		int z0 = (int)std::floor((lo.z - eps_line) / cell), z1 = (int)std::floor((hi.z + eps_line) / cell);
		for (int x = x0; x <= x1; x++)
			for (int y = y0; y <= y1; y++)
				for (int z = z0; z <= z1; z++) fn(cell_key(x, y, z));
	};
	for (int i = 0; i < (int)edges.size(); i++) {
		cells_of(edges[i], [&](int64_t key) { grid[key].push_back(i); });
	}

	// What lies across each edge: more of the same plane (a seam: one region), or a face at an angle.
	Regions regions((int)tris.size());
	std::vector<int> stamp(edges.size(), -1);
	for (int i = 0; i < (int)edges.size(); i++) {
		Edge &e = edges[i];
		const Tri &t = tris[e.tri];
		float coplanar = 0.0f, best = 0.0f, convex_len = 0.0f, concave_len = 0.0f;
		float best_angle = 0.0f;
		Vector3 best_n;
		int best_tri = -1;
		cells_of(e, [&](int64_t key) {
			auto it = grid.find(key);
			if (it == grid.end()) return;
			for (int j : it->second) {
				if (j == i || stamp[j] == i) continue;
				stamp[j] = i;
				const Edge &f = edges[j];
				if (f.tri == e.tri) continue;
				if (std::abs(e.dir.dot(f.dir)) < 0.999f) continue;
				Vector3 ca = f.a - e.a, da = f.b - e.a;
				float tc = ca.dot(e.dir), td = da.dot(e.dir);
				if ((ca - e.dir * tc).length() > eps_line || (da - e.dir * td).length() > eps_line) continue;
				float overlap = MIN(e.len, MAX(tc, td)) - MAX(0.0f, MIN(tc, td));
				if (overlap < eps_line * 4.0f) continue;
				const Tri &u = tris[f.tri];
				float facing = t.n.dot(u.n);
				const Vector3 &far = u.p[(f.k + 2) % 3];
				float side = t.n.dot(far - e.a);
				if (facing > 0.9995f && std::abs(side) < eps_line * 4.0f) {
					coplanar += overlap;
					regions.join(e.tri, f.tri);
				} else if (facing > -0.98f) {
					// Along a long edge the faces across can be many (a floor's edge along a wall the
					// compiler cut up): their overlaps add up, and the longest names the corner.
					(side < 0.0f ? convex_len : concave_len) += overlap;
					if (overlap > best) {
						best = overlap;
						best_angle = std::acos(CLAMP(facing, -1.0f, 1.0f));
						best_n = u.n;
						best_tri = f.tri;
					}
				}
			}
		});
		const float across = MAX(convex_len, concave_len);
		if (coplanar < 0.5f * e.len && across >= 0.3f * e.len && best_angle > 0.15f) {
			e.kind = convex_len >= concave_len ? 1 : -1;
			e.angle = best_angle;
			e.other_n = best_n;
			e.other_tri = best_tri;
		}
	}

	// The real edges, for the game to place things along (rubble at a wall's foot, trim on its top):
	// each from both sides, in global space.
	{
		PackedVector3Array ea, eb, inward_arr, normal_arr, other_arr;
		PackedInt32Array kinds;
		PackedStringArray textures, other_textures;
		for (const Edge &e : edges) {
			if (e.kind == 0) continue;
			const Tri &t = tris[e.tri];
			Vector3 inward = t.n.cross(e.dir).normalized();
			if (inward.dot(t.p[(e.k + 2) % 3] - e.a) < 0.0f) inward = -inward;
			ea.push_back(e.a);
			eb.push_back(e.b);
			inward_arr.push_back(inward);
			normal_arr.push_back(t.n);
			other_arr.push_back(e.other_n);
			kinds.push_back(e.kind);
			const Surf &sf = surfs[t.surf];
			textures.push_back(sf.mesh->surface_get_name(sf.surface));
			const Surf &of = surfs[tris[e.other_tri].surf];
			other_textures.push_back(of.mesh->surface_get_name(of.surface));
		}
		Dictionary info;
		info["a"] = ea;
		info["b"] = eb;
		info["inward"] = inward_arr;
		info["normal"] = normal_arr;
		info["other_normal"] = other_arr;
		info["kind"] = kinds;
		info["texture"] = textures;
		info["other_texture"] = other_textures;
		root->set_meta("goldsrc_edges", info);
	}

	// Each region's real edges, and each triangle's nearest few of them.
	std::unordered_map<int, std::vector<int>> region_edges;
	std::unordered_map<int, std::vector<int>> region_tris;
	for (int i = 0; i < (int)edges.size(); i++) {
		if (edges[i].kind != 0) region_edges[regions.find(edges[i].tri)].push_back(i);
	}
	for (int t = 0; t < (int)tris.size(); t++) region_tris[regions.find(t)].push_back(t);

	// Per surface vertex (de-indexed): four slots of vec4.
	std::vector<std::vector<float>> custom(surfs.size() * 4);
	for (size_t s = 0; s < surfs.size(); s++) {
		PackedInt32Array idx = surf_arrays[s][Mesh::ARRAY_INDEX];
		int count = idx.is_empty() ? PackedVector3Array(surf_arrays[s][Mesh::ARRAY_VERTEX]).size() : idx.size();
		for (int c = 0; c < 4; c++) custom[s * 4 + c].assign((size_t)count * 4, 0.0f);
	}

	struct Pick {
		float score;
		int edge;
	};
	for (auto &[reg, tlist] : region_tris) {
		auto it = region_edges.find(reg);
		if (it == region_edges.end()) continue;
		const std::vector<int> &elist = it->second;
		for (int t : tlist) {
			const Tri &tri = tris[t];
			std::vector<Pick> picks;
			for (int ei : elist) {
				const Edge &e = edges[ei];
				const Tri &owner = tris[e.tri];
				Vector3 inward = owner.n.cross(e.dir).normalized();
				if (inward.dot(owner.p[(e.k + 2) % 3] - e.a) < 0.0f) inward = -inward;
				float dmin = 1e30f, dmax = -1e30f, umin = 1e30f, umax = -1e30f;
				for (int c = 0; c < 3; c++) {
					Vector3 r = tri.p[c] - e.a;
					float d = r.dot(inward), u = r.dot(e.dir);
					dmin = MIN(dmin, d);
					dmax = MAX(dmax, d);
					umin = MIN(umin, u);
					umax = MAX(umax, u);
				}
				// Out of reach, across the edge's line (a region that is not convex), or beside it.
				if (dmin > reach || dmin < -eps_line * 4.0f || umax <= 0.0f || umin >= e.len) continue;
				picks.push_back({ MAX(dmin, 0.0f), ei });
			}
			if (picks.empty()) continue;
			std::sort(picks.begin(), picks.end(), [](const Pick &x, const Pick &y) { return x.score < y.score; });
			const Surf &sf = surfs[tri.surf];
			if (!sf.output) continue;
			Basis to_local = sf.xform.basis.inverse();
			for (int slot = 0; slot < 4 && slot < (int)picks.size(); slot++) {
				const Edge &e = edges[picks[slot].edge];
				const Tri &owner = tris[e.tri];
				Vector3 inward = owner.n.cross(e.dir).normalized();
				if (inward.dot(owner.p[(e.k + 2) % 3] - e.a) < 0.0f) inward = -inward;
				Vector3 out_local = to_local.xform(-inward).normalized() * e.angle;
				std::vector<float> &dst = custom[tri.surf * 4 + slot];
				for (int c = 0; c < 3; c++) {
					float d = MAX((tri.p[c] - e.a).dot(inward), 0.0f);
					size_t o = (size_t)tri.corner[c] * 4;
					dst[o + 0] = out_local.x;
					dst[o + 1] = out_local.y;
					dst[o + 2] = out_local.z;
					dst[o + 3] = e.kind > 0 ? d : -(d + 1e-4f);
				}
			}
		}
	}

	// The meshes again, de-indexed, with the slots.
	std::unordered_map<uint64_t, Ref<ArrayMesh>> rebuilt;
	int annotated = 0;
	for (size_t s = 0; s < surfs.size();) {
		if (!surfs[s].output) {
			s++;
			continue;
		}
		Ref<ArrayMesh> old = surfs[s].mesh;
		Ref<ArrayMesh> mesh;
		mesh.instantiate();
		// Every surface of the old mesh, in order, so surface override indices still line up.
		size_t first = s;
		for (int os = 0; os < old->get_surface_count(); os++) {
			Array arrays;
			bool ours = s < surfs.size() && surfs[s].mesh == old && surfs[s].surface == os;
			if (!ours) {
				arrays = old->surface_get_arrays(os);
				mesh->add_surface_from_arrays(old->surface_get_primitive_type(os), arrays);
			} else {
				arrays = surf_arrays[s];
				PackedInt32Array idx = arrays[Mesh::ARRAY_INDEX];
				if (!idx.is_empty()) {
					arrays[Mesh::ARRAY_VERTEX] = deindex(PackedVector3Array(arrays[Mesh::ARRAY_VERTEX]), idx, 1);
					if (arrays[Mesh::ARRAY_NORMAL].get_type() != Variant::NIL)
						arrays[Mesh::ARRAY_NORMAL] = deindex(PackedVector3Array(arrays[Mesh::ARRAY_NORMAL]), idx, 1);
					if (arrays[Mesh::ARRAY_TANGENT].get_type() != Variant::NIL)
						arrays[Mesh::ARRAY_TANGENT] = deindex(PackedFloat32Array(arrays[Mesh::ARRAY_TANGENT]), idx, 4);
					if (arrays[Mesh::ARRAY_COLOR].get_type() != Variant::NIL)
						arrays[Mesh::ARRAY_COLOR] = deindex(PackedColorArray(arrays[Mesh::ARRAY_COLOR]), idx, 1);
					if (arrays[Mesh::ARRAY_TEX_UV].get_type() != Variant::NIL)
						arrays[Mesh::ARRAY_TEX_UV] = deindex(PackedVector2Array(arrays[Mesh::ARRAY_TEX_UV]), idx, 1);
					if (arrays[Mesh::ARRAY_TEX_UV2].get_type() != Variant::NIL)
						arrays[Mesh::ARRAY_TEX_UV2] = deindex(PackedVector2Array(arrays[Mesh::ARRAY_TEX_UV2]), idx, 1);
					arrays[Mesh::ARRAY_INDEX] = Variant();
				}
				const Mesh::ArrayType slots[4] = { Mesh::ARRAY_CUSTOM0, Mesh::ARRAY_CUSTOM1, Mesh::ARRAY_CUSTOM2, Mesh::ARRAY_CUSTOM3 };
				uint64_t flags = 0;
				for (int c = 0; c < 4; c++) {
					const std::vector<float> &src = custom[s * 4 + c];
					PackedFloat32Array packed;
					packed.resize((int64_t)src.size());
					if (!src.empty()) memcpy(packed.ptrw(), src.data(), src.size() * sizeof(float));
					arrays[slots[c]] = packed;
				}
				flags |= (uint64_t)Mesh::ARRAY_CUSTOM_RGBA_FLOAT << Mesh::ARRAY_FORMAT_CUSTOM0_SHIFT;
				flags |= (uint64_t)Mesh::ARRAY_CUSTOM_RGBA_FLOAT << Mesh::ARRAY_FORMAT_CUSTOM1_SHIFT;
				flags |= (uint64_t)Mesh::ARRAY_CUSTOM_RGBA_FLOAT << Mesh::ARRAY_FORMAT_CUSTOM2_SHIFT;
				flags |= (uint64_t)Mesh::ARRAY_CUSTOM_RGBA_FLOAT << Mesh::ARRAY_FORMAT_CUSTOM3_SHIFT;
				mesh->add_surface_from_arrays(old->surface_get_primitive_type(os), arrays, Array(), Dictionary(), (BitField<Mesh::ArrayFormat>)flags);
				annotated++;
				s++;
			}
			int ns = mesh->get_surface_count() - 1;
			mesh->surface_set_name(ns, old->surface_get_name(os));
			mesh->surface_set_material(ns, old->surface_get_material(os));
		}
		if (s == first) s++;  // a mesh none of whose surfaces were ours (cannot happen) moves on
		mesh->set_custom_aabb(old->get_custom_aabb());
		rebuilt[old->get_instance_id()] = mesh;
	}
	for (MeshInstance3D *mi : instances) {
		Ref<ArrayMesh> m = mi->get_mesh();
		if (m.is_null()) continue;
		auto it = rebuilt.find(m->get_instance_id());
		if (it != rebuilt.end()) mi->set_mesh(it->second);
	}
	return annotated;
}
