#include "goldsrc_edges.h"

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/image.hpp>
#include <godot_cpp/classes/shader_material.hpp>
#include <godot_cpp/classes/texture2d.hpp>
#include <godot_cpp/classes/material.hpp>
#include <godot_cpp/classes/mesh.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <numeric>
#include <tuple>
#include <unordered_map>
#include <vector>

using namespace godot;

namespace {

// A world triangle, in the map root's space (global), and where its corners live in its surface.
struct Tri {
	Vector3 p[3];
	Vector3 n;
	int surf = 0;  // index into Map::surfs
	int corner[3] = { 0, 0, 0 };  // the surface's (de-indexed) vertex for each corner
};

// One mesh surface being read, and rewritten.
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
	float covered = 0.0f;  // how much of it other faces share, any way round
	bool inside = false;  // inside a flat region: more of the same plane lies across it
};

// Union-find over triangles: the flat regions.
struct Regions {
	std::vector<int> parent;
	void reset(int n) {
		parent.resize(n);
		std::iota(parent.begin(), parent.end(), 0);
	}
	int find(int i) {
		while (parent[i] != i) {
			parent[i] = parent[parent[i]];
			i = parent[i];
		}
		return i;
	}
	void join(int a, int b) { parent[find(a)] = find(b); }
};

// A map's world faces, read once: their surfaces (de-indexed, in the meshes' own space), their
// triangles (global), their edges and what lies across each, and the flat regions.
struct Map {
	std::vector<MeshInstance3D *> instances;
	std::vector<Surf> surfs;
	std::vector<Array> arrays;
	std::vector<Tri> tris;
	std::vector<Edge> edges;
	Regions regions;
	float eps = 1e-3f;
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

// Every attribute array a triangle at a time, so each corner is its own vertex, and without any
// slots an earlier pass left.
Array deindex_arrays(const Array &in) {
	Array arrays = in.duplicate();
	for (int c = Mesh::ARRAY_CUSTOM0; c <= Mesh::ARRAY_CUSTOM3; c++) arrays[c] = Variant();
	PackedInt32Array idx = arrays[Mesh::ARRAY_INDEX];
	if (idx.is_empty()) return arrays;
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
	return arrays;
}

// The world surfaces under root, read into m.
bool gather(Node *root, Map &m) {
	collect(root, m.instances);
	std::unordered_map<uint64_t, bool> seen_mesh;
	for (MeshInstance3D *mi : m.instances) {
		Ref<ArrayMesh> mesh = mi->get_mesh();
		if (mesh.is_null()) continue;
		// A mesh drawn twice (water's depth twin) is read once; world meshes are not shared.
		if (seen_mesh.count(mesh->get_instance_id())) continue;
		seen_mesh[mesh->get_instance_id()] = true;
		Transform3D xform = mi->get_global_transform();
		// A wall whose top the mapper capped with sky still has an edge there: the sky's faces are
		// read for where they meet the walls, and left as they are.
		const bool sky = mi->has_meta("is_sky_surface");
		for (int s = 0; s < mesh->get_surface_count(); s++) {
			if (mesh->surface_get_primitive_type(s) != Mesh::PRIMITIVE_TRIANGLES) continue;
			Array raw = mesh->surface_get_arrays(s);
			// World faces carry the lightmap's UV2; anything else is not a lit brush face.
			if (!sky && raw[Mesh::ARRAY_TEX_UV2].get_type() == Variant::NIL) continue;
			Array arrays = deindex_arrays(raw);
			PackedVector3Array verts = arrays[Mesh::ARRAY_VERTEX];
			Surf sf;
			sf.mi = mi;
			sf.mesh = mesh;
			sf.surface = s;
			sf.xform = xform;
			sf.output = !sky;
			int si = (int)m.surfs.size();
			m.surfs.push_back(sf);
			m.arrays.push_back(arrays);
			for (int i = 0; i + 2 < verts.size(); i += 3) {
				Tri t;
				t.surf = si;
				for (int c = 0; c < 3; c++) {
					t.corner[c] = i + c;
					t.p[c] = xform.xform(verts[i + c]);
				}
				// Godot's front faces wind clockwise, so the face's normal is this way round.
				Vector3 n = (t.p[2] - t.p[0]).cross(t.p[1] - t.p[0]);
				if (n.length_squared() < 1e-14f) continue;
				t.n = n.normalized();
				m.tris.push_back(t);
			}
		}
	}
	return !m.tris.empty();
}

// What lies across each edge: more of the same plane (a seam: one region), or a face at an angle.
void classify(Map &m) {
	std::vector<Tri> &tris = m.tris;
	std::vector<Edge> &edges = m.edges;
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
	m.eps = eps_line;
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
	m.regions.reset((int)tris.size());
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
				if (overlap > 0.0f) e.covered += overlap;
				if (overlap < eps_line * 4.0f) continue;
				const Tri &u = tris[f.tri];
				float facing = t.n.dot(u.n);
				const Vector3 &far = u.p[(f.k + 2) % 3];
				float side = t.n.dot(far - e.a);
				if (facing > 0.9995f && std::abs(side) < eps_line * 4.0f) {
					coplanar += overlap;
					m.regions.join(e.tri, f.tri);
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
		e.inside = coplanar >= 0.5f * e.len;
		const float across = MAX(convex_len, concave_len);
		if (coplanar < 0.5f * e.len && across >= 0.3f * e.len && best_angle > 0.15f) {
			e.kind = convex_len >= concave_len ? 1 : -1;
			e.angle = best_angle;
			e.other_n = best_n;
			e.other_tri = best_tri;
		}
	}
}

// The edge's direction into its own face, in the face's plane.
Vector3 inward_of(const Map &m, const Edge &e) {
	const Tri &t = m.tris[e.tri];
	Vector3 inward = t.n.cross(e.dir).normalized();
	if (inward.dot(t.p[(e.k + 2) % 3] - e.a) < 0.0f) inward = -inward;
	return inward;
}

const Mesh::ArrayType CUSTOM_SLOTS[4] = { Mesh::ARRAY_CUSTOM0, Mesh::ARRAY_CUSTOM1, Mesh::ARRAY_CUSTOM2, Mesh::ARRAY_CUSTOM3 };

// The meshes again, from m.arrays, with custom (four vec4 slots per vertex, per surface) if given.
int write(Map &m, const std::vector<std::vector<float>> *custom) {
	std::unordered_map<uint64_t, Ref<ArrayMesh>> rebuilt;
	int written = 0;
	for (size_t s = 0; s < m.surfs.size();) {
		if (!m.surfs[s].output) {
			s++;
			continue;
		}
		Ref<ArrayMesh> old = m.surfs[s].mesh;
		Ref<ArrayMesh> mesh;
		mesh.instantiate();
		// Every surface of the old mesh, in order, so surface override indices still line up.
		size_t first = s;
		for (int os = 0; os < old->get_surface_count(); os++) {
			bool ours = s < m.surfs.size() && m.surfs[s].mesh == old && m.surfs[s].surface == os;
			if (!ours) {
				mesh->add_surface_from_arrays(old->surface_get_primitive_type(os), old->surface_get_arrays(os));
			} else {
				Array arrays = m.arrays[s];
				uint64_t flags = 0;
				if (custom) {
					for (int c = 0; c < 4; c++) {
						const std::vector<float> &src = (*custom)[s * 4 + c];
						PackedFloat32Array packed;
						packed.resize((int64_t)src.size());
						if (!src.empty()) memcpy(packed.ptrw(), src.data(), src.size() * sizeof(float));
						arrays[CUSTOM_SLOTS[c]] = packed;
					}
					flags |= (uint64_t)Mesh::ARRAY_CUSTOM_RGBA_FLOAT << Mesh::ARRAY_FORMAT_CUSTOM0_SHIFT;
					flags |= (uint64_t)Mesh::ARRAY_CUSTOM_RGBA_FLOAT << Mesh::ARRAY_FORMAT_CUSTOM1_SHIFT;
					flags |= (uint64_t)Mesh::ARRAY_CUSTOM_RGBA_FLOAT << Mesh::ARRAY_FORMAT_CUSTOM2_SHIFT;
					flags |= (uint64_t)Mesh::ARRAY_CUSTOM_RGBA_FLOAT << Mesh::ARRAY_FORMAT_CUSTOM3_SHIFT;
				}
				mesh->add_surface_from_arrays(old->surface_get_primitive_type(os), arrays, Array(), Dictionary(), (BitField<Mesh::ArrayFormat>)flags);
				written++;
				s++;
			}
			int ns = mesh->get_surface_count() - 1;
			mesh->surface_set_name(ns, old->surface_get_name(os));
			mesh->surface_set_material(ns, old->surface_get_material(os));
		}
		if (s == first) s++;
		mesh->set_custom_aabb(old->get_custom_aabb());
		rebuilt[old->get_instance_id()] = mesh;
	}
	for (MeshInstance3D *mi : m.instances) {
		Ref<ArrayMesh> mm = mi->get_mesh();
		if (mm.is_null()) continue;
		auto it = rebuilt.find(mm->get_instance_id());
		if (it != rebuilt.end()) mi->set_mesh(it->second);
	}
	return written;
}

// Barycentric weights of q (projected onto the triangle's plane) on a, b, c; outside it too.
Vector3 bary(const Vector3 &a, const Vector3 &b, const Vector3 &c, const Vector3 &q) {
	Vector3 v0 = b - a, v1 = c - a, v2 = q - a;
	float d00 = v0.dot(v0), d01 = v0.dot(v1), d11 = v1.dot(v1), d20 = v2.dot(v0), d21 = v2.dot(v1);
	float den = d00 * d11 - d01 * d01;
	if (std::abs(den) < 1e-20f) return Vector3(1, 0, 0);
	float v = (d11 * d20 - d01 * d21) / den;
	float w = (d00 * d21 - d01 * d20) / den;
	return Vector3(1.0f - v - w, v, w);
}

// New vertices for a surface, appended after the bevel.
struct Extra {
	PackedVector3Array verts, normals;
	PackedFloat32Array tangents;
	PackedVector2Array uvs, uv2s;
	PackedColorArray colors;
};

// A vertex at global q on a surface, its texture and lightmap where triangle `from` (of that
// surface, at its original corners) would put them, and normal n (global).
void add_vertex(const Map &m, Extra &x, const Array &arrays, const Tri &from, const Vector3 orig[3],
		const Vector3 &q, const Vector3 &n) {
	const Surf &sf = m.surfs[from.surf];
	Vector3 w = bary(orig[0], orig[1], orig[2], q);
	PackedVector2Array uv = arrays[Mesh::ARRAY_TEX_UV];
	PackedVector2Array uv2 = arrays[Mesh::ARRAY_TEX_UV2];
	PackedFloat32Array tan = arrays[Mesh::ARRAY_TANGENT];
	PackedColorArray col = arrays[Mesh::ARRAY_COLOR];
	const int c0 = from.corner[0], c1 = from.corner[1], c2 = from.corner[2];
	Transform3D to_local = sf.xform.affine_inverse();
	x.verts.push_back(to_local.xform(q));
	x.normals.push_back(to_local.basis.xform(n).normalized());
	if (!uv.is_empty()) x.uvs.push_back(uv[c0] * w.x + uv[c1] * w.y + uv[c2] * w.z);
	if (!uv2.is_empty()) x.uv2s.push_back(uv2[c0] * w.x + uv2[c1] * w.y + uv2[c2] * w.z);
	if (!tan.is_empty()) {
		for (int k = 0; k < 4; k++) x.tangents.push_back(tan[c0 * 4 + k]);
	}
	if (!col.is_empty()) x.colors.push_back(col[c0]);
}

// Textures that keep their edges: see-through and liquid ones, the sky, and tool textures.
bool keeps_edges(const String &name) {
	if (name.is_empty()) return true;
	char32_t c = name[0];
	if (c == '{' || c == '!' || c == '*' || c == '~') return true;
	String low = name.to_lower();
	return low == "sky" || low == "clip" || low == "null" || low == "blackness" || low == "black";
}

// The real edges, for the game to place things along (rubble at a wall's foot, trim on its top):
// each from both sides, in global space.
Dictionary edges_info(const Map &m) {
	PackedVector3Array ea, eb, inward_arr, normal_arr, other_arr;
	PackedInt32Array kinds;
	PackedStringArray textures, other_textures;
	for (const Edge &e : m.edges) {
		if (e.kind == 0) continue;
		const Tri &t = m.tris[e.tri];
		ea.push_back(e.a);
		eb.push_back(e.b);
		inward_arr.push_back(inward_of(m, e));
		normal_arr.push_back(t.n);
		other_arr.push_back(e.other_n);
		kinds.push_back(e.kind);
		const Surf &sf = m.surfs[t.surf];
		textures.push_back(sf.mesh->surface_get_name(sf.surface));
		const Surf &of = m.surfs[m.tris[e.other_tri].surf];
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
	return info;
}

// The edges of m's lit faces that nothing closes: no other face shares them, and they don't lie on
// another face (a round's end lying on the floor it stands on is closed). m must be classified.
std::vector<int> open_of(const Map &m) {
	const float cell = 1.0f;
	std::unordered_map<int64_t, std::vector<int>> grid;
	for (int t = 0; t < (int)m.tris.size(); t++) {
		const Tri &tri = m.tris[t];
		Vector3 lo = tri.p[0].min(tri.p[1]).min(tri.p[2]), hi = tri.p[0].max(tri.p[1]).max(tri.p[2]);
		for (int x = (int)std::floor(lo.x / cell); x <= (int)std::floor(hi.x / cell); x++)
			for (int y = (int)std::floor(lo.y / cell); y <= (int)std::floor(hi.y / cell); y++)
				for (int z = (int)std::floor(lo.z / cell); z <= (int)std::floor(hi.z / cell); z++)
					grid[cell_key(x, y, z)].push_back(t);
	}
	auto on_a_face = [&](const Vector3 &q, int self) {
		auto it = grid.find(cell_key((int)std::floor(q.x / cell), (int)std::floor(q.y / cell), (int)std::floor(q.z / cell)));
		if (it == grid.end()) return false;
		for (int t : it->second) {
			if (t == self) continue;
			const Tri &tri = m.tris[t];
			if (std::abs(tri.n.dot(q - tri.p[0])) > 2e-3f) continue;
			Vector3 w = bary(tri.p[0], tri.p[1], tri.p[2], q);
			if (w.x > -1e-3f && w.y > -1e-3f && w.z > -1e-3f) return true;
		}
		return false;
	};
	std::vector<int> out;
	for (int i = 0; i < (int)m.edges.size(); i++) {
		const Edge &e = m.edges[i];
		if (!m.surfs[m.tris[e.tri].surf].output) continue;
		if (e.covered < 0.5f * e.len && !on_a_face((e.a + e.b) * 0.5f, e.tri)) out.push_back(i);
	}
	return out;
}

} // namespace

void GoldSrcEdges::_bind_methods() {
	ClassDB::bind_static_method("GoldSrcEdges", D_METHOD("annotate", "root", "reach"), &GoldSrcEdges::annotate);
	ClassDB::bind_static_method("GoldSrcEdges", D_METHOD("find", "root"), &GoldSrcEdges::find);
	ClassDB::bind_static_method("GoldSrcEdges", D_METHOD("light", "root", "points", "normals"), &GoldSrcEdges::light);
	ClassDB::bind_static_method("GoldSrcEdges", D_METHOD("bevel", "root", "width"), &GoldSrcEdges::bevel);
}

PackedColorArray GoldSrcEdges::light(Node *root, const PackedVector3Array &points, const PackedVector3Array &normals) {
	// The light for each point, then its sky shares, so out[i] and out[points.size() + i].
	PackedColorArray out;
	const int n_points = (int)points.size();
	out.resize(n_points * 2);
	for (int i = 0; i < n_points; i++) {
		out.set(i, Color(1, 1, 1, 1));
		out.set(n_points + i, Color(1, 0, 0, -1));
	}
	ERR_FAIL_NULL_V(root, out);
	ERR_FAIL_COND_V(points.size() != normals.size(), out);
	Map m;
	if (!gather(root, m)) return out;
	// Each surface's lightmap (style 0) and sky share, as images, and its overbright.
	struct Lit {
		Ref<Image> lm, sun;
		float overbright = 1.0f;
		bool ok = false;
	};
	std::vector<Lit> lit(m.surfs.size());
	std::unordered_map<uint64_t, Ref<Image>> images;
	auto image_of = [&](const Variant &v) -> Ref<Image> {
		Ref<Texture2D> tex = v;
		if (tex.is_null()) return Ref<Image>();
		auto it = images.find(tex->get_instance_id());
		if (it != images.end()) return it->second;
		Ref<Image> img = tex->get_image();
		if (img.is_valid()) {
			if (img->is_compressed()) img->decompress();
			img->convert(Image::FORMAT_RGBF);
		}
		images[tex->get_instance_id()] = img;
		return img;
	};
	for (size_t s = 0; s < m.surfs.size(); s++) {
		const Surf &sf = m.surfs[s];
		if (!sf.output) continue;
		Ref<ShaderMaterial> mat = sf.mi->get_active_material(sf.surface);
		if (mat.is_null()) continue;
		lit[s].lm = image_of(mat->get_shader_parameter("lm_layer0"));
		lit[s].sun = image_of(mat->get_shader_parameter("lm_sun"));
		Variant ob = mat->get_shader_parameter("overbright");
		lit[s].overbright = ob.get_type() == Variant::NIL ? 1.0f : (float)ob;
		lit[s].ok = lit[s].lm.is_valid() && lit[s].lm->get_width() > 1;
	}
	auto sample = [](const Ref<Image> &img, Vector2 uv) -> Color {
		if (img.is_null()) return Color(0, 0, 0);
		const int w = img->get_width(), h = img->get_height();
		float x = CLAMP(uv.x * w - 0.5f, 0.0f, (float)(w - 1)), y = CLAMP(uv.y * h - 0.5f, 0.0f, (float)(h - 1));
		int x0 = (int)x, y0 = (int)y, x1 = MIN(x0 + 1, w - 1), y1 = MIN(y0 + 1, h - 1);
		float fx = x - x0, fy = y - y0;
		Color a = img->get_pixel(x0, y0).lerp(img->get_pixel(x1, y0), fx);
		Color b = img->get_pixel(x0, y1).lerp(img->get_pixel(x1, y1), fx);
		return a.lerp(b, fy);
	};
	// The lit faces in a grid, by their bounds.
	const float cell = 1.0f;
	std::unordered_map<int64_t, std::vector<int>> grid;
	for (int t = 0; t < (int)m.tris.size(); t++) {
		const Tri &tri = m.tris[t];
		if (!lit[tri.surf].ok) continue;
		Vector3 lo = tri.p[0].min(tri.p[1]).min(tri.p[2]), hi = tri.p[0].max(tri.p[1]).max(tri.p[2]);
		for (int x = (int)std::floor(lo.x / cell); x <= (int)std::floor(hi.x / cell); x++)
			for (int y = (int)std::floor(lo.y / cell); y <= (int)std::floor(hi.y / cell); y++)
				for (int z = (int)std::floor(lo.z / cell); z <= (int)std::floor(hi.z / cell); z++)
					grid[cell_key(x, y, z)].push_back(t);
	}
	auto closest_on = [](const Tri &t, const Vector3 &q) {
		// Closest point on the triangle (Ericson).
		Vector3 a = t.p[0], b = t.p[1], c = t.p[2];
		Vector3 ab = b - a, ac = c - a, ap = q - a;
		float d1 = ab.dot(ap), d2 = ac.dot(ap);
		if (d1 <= 0 && d2 <= 0) return a;
		Vector3 bp = q - b;
		float d3 = ab.dot(bp), d4 = ac.dot(bp);
		if (d3 >= 0 && d4 <= d3) return b;
		float vc = d1 * d4 - d3 * d2;
		if (vc <= 0 && d1 >= 0 && d3 <= 0) return a + ab * (d1 / (d1 - d3));
		Vector3 cp = q - c;
		float d5 = ab.dot(cp), d6 = ac.dot(cp);
		if (d6 >= 0 && d5 <= d6) return c;
		float vb = d5 * d2 - d1 * d6;
		if (vb <= 0 && d2 >= 0 && d6 <= 0) return a + ac * (d2 / (d2 - d6));
		float va = d3 * d6 - d5 * d4;
		if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
		float den = 1.0f / (va + vb + vc);
		return a + ab * (vb * den) + ac * (vc * den);
	};
	for (int i = 0; i < points.size(); i++) {
		const Vector3 q = points[i];
		const Vector3 n = normals[i].normalized();
		int best = -1;
		float best_score = 1e30f;
		Vector3 best_at;
		const int cx = (int)std::floor(q.x / cell), cy = (int)std::floor(q.y / cell), cz = (int)std::floor(q.z / cell);
		for (int ring = 1; ring <= 2 && best < 0; ring++) {
			for (int x = cx - ring; x <= cx + ring; x++)
				for (int y = cy - ring; y <= cy + ring; y++)
					for (int z = cz - ring; z <= cz + ring; z++) {
						auto it = grid.find(cell_key(x, y, z));
						if (it == grid.end()) continue;
						for (int t : it->second) {
							const Tri &tri = m.tris[t];
							// A face that faces the same way, in front of which the point lies.
							float facing = tri.n.dot(n);
							if (facing < 0.5f) continue;
							Vector3 at = closest_on(tri, q);
							float side = tri.n.dot(q - at);
							if (side < -0.15f) continue;
							float score = at.distance_to(q) + (1.0f - facing) * 0.5f;
							if (score < best_score) {
								best_score = score;
								best = t;
								best_at = at;
							}
						}
					}
		}
		if (best < 0) continue;  // nothing lit faces that way nearby
		const Tri &tri = m.tris[best];
		const Array &arrays = m.arrays[tri.surf];
		PackedVector2Array uv2 = arrays[Mesh::ARRAY_TEX_UV2];
		if (uv2.is_empty()) continue;
		Vector3 w = bary(tri.p[0], tri.p[1], tri.p[2], best_at);
		Vector2 uv = uv2[tri.corner[0]] * w.x + uv2[tri.corner[1]] * w.y + uv2[tri.corner[2]] * w.z;
		const Lit &l = lit[tri.surf];
		Color lm = sample(l.lm, uv);
		Color sun = sample(l.sun, uv);
		out.set(i, Color(lm.r * l.overbright, lm.g * l.overbright, lm.b * l.overbright, 1.0f));
		out.set(n_points + i, Color(sun.r, sun.g, 0.0f, 1.0f));
	}
	return out;
}

Dictionary GoldSrcEdges::find(Node *root) {
	ERR_FAIL_NULL_V(root, Dictionary());
	ERR_FAIL_COND_V_MSG(!root->is_inside_tree(), Dictionary(), "GoldSrcEdges.find: the map must be in the tree.");
	Map m;
	if (!gather(root, m)) return Dictionary();
	classify(m);
	return edges_info(m);
}

int GoldSrcEdges::bevel(Node *root, float width) {
	ERR_FAIL_NULL_V(root, 0);
	ERR_FAIL_COND_V_MSG(!root->is_inside_tree(), 0, "GoldSrcEdges.bevel: the map must be in the tree.");
	if (width <= 0.0f) return 0;
	Map m;
	if (!gather(root, m)) return 0;
	classify(m);
	const float eps = m.eps * 4.0f;
	const int nt = (int)m.tris.size();
	std::vector<int> region(nt);
	for (int t = 0; t < nt; t++) region[t] = m.regions.find(t);

	// A line of a region's edge that is to be bevelled: the region's side of an outside corner,
	// made of the edge segments along it.
	struct Line {
		int region = 0, other_region = 0, partner = -1;
		Vector3 inward, dir, n, other_n;
		float d = 0.0f, umin = 0.0f, umax = 0.0f;
		Vector3 pmin, pmax;  // the ends, where u is umin and umax
		bool on = true;
		std::vector<int> segs;
	};
	std::vector<Line> lines;
	std::unordered_map<int, std::vector<int>> region_lines;
	auto surf_name = [&](int tri) {
		const Surf &s = m.surfs[m.tris[tri].surf];
		return s.mesh->surface_get_name(s.surface);
	};
	for (int i = 0; i < (int)m.edges.size(); i++) {
		const Edge &e = m.edges[i];
		if (e.kind != 1 || e.angle < 0.6f || e.angle > 2.5f || e.other_tri < 0) continue;
		if (!m.surfs[m.tris[e.tri].surf].output || !m.surfs[m.tris[e.other_tri].surf].output) continue;
		if (keeps_edges(surf_name(e.tri)) || keeps_edges(surf_name(e.other_tri))) continue;
		const int r = region[e.tri];
		Vector3 inward = inward_of(m, e);
		float d = inward.dot(e.a);
		int found = -1;
		for (int li : region_lines[r]) {
			Line &l = lines[li];
			if (l.inward.dot(inward) > 0.999f && std::abs(l.d - d) < eps && l.other_region == region[e.other_tri]) {
				found = li;
				break;
			}
		}
		if (found < 0) {
			Line l;
			l.region = r;
			l.other_region = region[e.other_tri];
			l.inward = inward;
			l.dir = e.dir;
			l.n = m.tris[e.tri].n;
			l.other_n = e.other_n;
			l.d = d;
			l.umin = 1e30f;
			l.umax = -1e30f;
			found = (int)lines.size();
			lines.push_back(l);
			region_lines[r].push_back(found);
		}
		Line &l = lines[found];
		l.segs.push_back(i);
		float ua = l.dir.dot(e.a), ub = l.dir.dot(e.b);
		if (ua < l.umin) { l.umin = ua; l.pmin = e.a; }
		if (ub < l.umin) { l.umin = ub; l.pmin = e.b; }
		if (ua > l.umax) { l.umax = ua; l.pmax = e.a; }
		if (ub > l.umax) { l.umax = ub; l.pmax = e.b; }
	}
	if (lines.empty()) return 0;
	// Each line's partner: the other region's side of the same corner.
	for (int li = 0; li < (int)lines.size(); li++) {
		Line &l = lines[li];
		for (int lj : region_lines[l.other_region]) {
			const Line &o = lines[lj];
			if (o.other_region != l.region || std::abs(o.dir.dot(l.dir)) < 0.999f) continue;
			const Edge &e = m.edges[l.segs[0]];
			if (std::abs(o.inward.dot(e.a) - o.d) < eps) {
				l.partner = lj;
				break;
			}
		}
		if (l.partner < 0) l.on = false;
	}

	std::unordered_map<int, std::vector<int>> region_tris;
	for (int t = 0; t < nt; t++) region_tris[region[t]].push_back(t);

	// How far in each region's edges move: the width asked for, or less where the region is narrow
	// (a thin trim, a step's riser), so no triangle turns over.
	std::unordered_map<int, float> region_w;
	for (auto &[r, ls] : region_lines) {
		float w = width;
		for (int li : ls) {
			const Line &l = lines[li];
			for (int t : region_tris[r]) {
				for (int c = 0; c < 3; c++) {
					float dist = l.inward.dot(m.tris[t].p[c]) - l.d;
					if (dist > eps) w = MIN(w, 0.45f * dist);
				}
			}
		}
		region_w[r] = w;
	}

	// Each region's own boundary: the edges of its faces that more of its plane doesn't continue.
	std::unordered_map<int, std::vector<int>> region_rim;
	for (int i = 0; i < (int)m.edges.size(); i++) {
		if (!m.edges[i].inside) region_rim[region[m.edges[i].tri]].push_back(i);
	}

	// Where a region's point goes, so the faces still meet. On two of its lines, in by the width from
	// both (a mitre). On one, along the region's other rim edge from the point, by as far as takes it
	// the width in from the line, so the face it shares that edge with still meets it (a wall's foot
	// stays on the floor, however the floor meets it); in from the line where the rim only runs on
	// along it. False where no such move keeps the faces together: on more than two lines, on two
	// facing each other, at a line's end where the rim runs on along the line past it unrounded, or
	// where the only edge to slide along runs back out of the face.
	auto move = [&](int r, const Vector3 &p, Vector3 &out) -> bool {
		out = p;
		auto it = region_lines.find(r);
		if (it == region_lines.end()) return true;
		const float w = region_w[r];
		const Line *on[2] = { nullptr, nullptr };
		int count = 0;
		for (int li : it->second) {
			const Line &l = lines[li];
			if (!l.on) continue;
			if (std::abs(l.inward.dot(p) - l.d) > eps) continue;
			float u = l.dir.dot(p);
			if (u < l.umin - eps || u > l.umax + eps) continue;
			bool dup = false;
			for (int k = 0; k < count; k++) dup |= on[k]->inward.dot(l.inward) > 0.999f;
			if (dup) continue;
			if (count == 2) return false;
			on[count++] = &l;
		}
		if (count == 2) {
			float c = on[0]->inward.dot(on[1]->inward);
			if (1.0f + c < 0.01f) return false;
			out = p + (on[0]->inward + on[1]->inward) * (w / (1.0f + c));
			return true;
		}
		if (count == 0) return true;
		const Line &l = *on[0];
		// Is q on one of this region's lines that is on and runs with l (l itself, or another
		// stretch of the same corner)?
		auto rounded_at = [&](const Vector3 &q) {
			for (int li : it->second) {
				const Line &o = lines[li];
				if (!o.on || o.inward.dot(l.inward) < 0.999f || std::abs(o.inward.dot(q) - o.d) > eps) continue;
				float u = o.dir.dot(q);
				if (u >= o.umin - eps && u <= o.umax + eps) return true;
			}
			return false;
		};
		Vector3 slide;
		float best = 0.0f;
		bool other = false;
		auto rim = region_rim.find(r);
		if (rim != region_rim.end()) {
			for (int ei : rim->second) {
				const Edge &e = m.edges[ei];
				Vector3 q;
				if (e.a.distance_to(p) < eps) {
					q = e.b;
				} else if (e.b.distance_to(p) < eps) {
					q = e.a;
				} else {
					continue;
				}
				Vector3 d = (q - p) / MAX(q.distance_to(p), 1e-6f);
				if (std::abs(d.dot(l.dir)) > 0.999f) {
					// Running on along the corner: fine while the rest is rounded too.
					if (!rounded_at(q)) return false;
					continue;
				}
				other = true;
				float in = d.dot(l.inward);
				if (in > best) {
					best = in;
					slide = d;
				}
			}
		}
		if (!other) {
			out = p + l.inward * w;
		} else if (best > 0.2f) {
			out = p + slide * (w / best);
		} else {
			return false;
		}
		return true;
	};

	// A region whose moves would turn a triangle over, or meet three corners at a point, keeps its
	// edges, and so does its partners' side; repeat until nothing changes.
	auto validate = [&]() {
	for (int pass = 0; pass < 16; pass++) {
		bool changed = false;
		for (auto &[r, ls] : region_lines) {
			bool any_on = false;
			for (int li : ls) any_on |= lines[li].on;
			if (!any_on) continue;
			bool ok = true;
			for (int t : region_tris[r]) {
				const Tri &tri = m.tris[t];
				Vector3 q[3];
				for (int c = 0; c < 3 && ok; c++) ok = move(r, tri.p[c], q[c]);
				if (!ok) break;
				Vector3 n = (q[2] - q[0]).cross(q[1] - q[0]);
				if (!(n.dot(tri.n) > 1e-10f)) {  // so a NaN fails too
					ok = false;
					break;
				}
			}
			if (!ok) {
				for (int li : ls) {
					if (lines[li].on) {
						lines[li].on = false;
						if (lines[li].partner >= 0) lines[lines[li].partner].on = false;
						changed = true;
					}
				}
			}
		}
		for (Line &l : lines) {
			if (l.on && (l.partner < 0 || !lines[l.partner].on)) {
				l.on = false;
				changed = true;
			}
		}
		// Where rounded corners end at a point, one ends against the faces there and three close
		// with a patch (a box's corner); two that meet at an angle, or more than three, would leave
		// a hole, so the shorter go until they don't. Two along one line just carry on.
		std::map<std::tuple<int64_t, int64_t, int64_t>, std::vector<int>> at_point;
		const double grid = eps * 2.0;
		auto point_key = [&](const Vector3 &q) {
			return std::make_tuple((int64_t)std::llround(q.x / grid), (int64_t)std::llround(q.y / grid), (int64_t)std::llround(q.z / grid));
		};
		for (int li = 0; li < (int)lines.size(); li++) {
			const Line &l = lines[li];
			if (!l.on || l.partner < li) continue;  // each corner once
			at_point[point_key(l.pmin)].push_back(li);
			at_point[point_key(l.pmax)].push_back(li);
		}
		for (auto &[key, ls] : at_point) {
			int corners = (int)ls.size();
			if (corners == 2 && std::abs(lines[ls[0]].dir.dot(lines[ls[1]].dir)) > 0.999f) continue;
			if (corners == 1 || corners == 3) continue;
			std::sort(ls.begin(), ls.end(), [&](int x, int y) {
				return lines[x].umax - lines[x].umin < lines[y].umax - lines[y].umin;
			});
			const int drop = corners == 2 ? 1 : corners - 3;
			for (int k = 0; k < drop; k++) {
				Line &l = lines[ls[k]];
				if (!l.on) continue;
				l.on = false;
				lines[l.partner].on = false;
				changed = true;
			}
		}
		if (!changed) break;
	}
	};

	// What the rounds make of the map: its faces' arrays with the faces moved in, the rounds' and
	// caps' new faces, and every face as it now stands with the line or region it came of.
	struct Built {
		std::vector<Array> arrays;
		std::vector<Extra> extra;
		std::vector<bool> touched;
		std::vector<Tri> result;
		std::vector<int> owner;  // a line, or -1 - the region, for each of result
		int strips = 0, patches = 0;
	};
	std::vector<std::array<Vector3, 3>> orig(nt);  // the faces' corners before, for their mapping
	for (int t = 0; t < nt; t++) orig[t] = { m.tris[t].p[0], m.tris[t].p[1], m.tris[t].p[2] };
	auto build = [&]() -> Built {
	Built out;
	out.arrays.resize(m.arrays.size());
	for (size_t i = 0; i < m.arrays.size(); i++) out.arrays[i] = m.arrays[i].duplicate();
	out.extra.resize(m.surfs.size());
	out.touched.assign(m.surfs.size(), false);
	std::vector<Tri> tris = m.tris;
	// Move the faces in.
	for (auto &[r, ls] : region_lines) {
		bool any_on = false;
		for (int li : ls) any_on |= lines[li].on;
		if (!any_on) continue;
		for (int t : region_tris[r]) {
			Tri &tri = tris[t];
			Vector3 q[3];
			bool moved = false;
			for (int c = 0; c < 3; c++) {
				move(r, tri.p[c], q[c]);
				moved |= !q[c].is_equal_approx(tri.p[c]);
			}
			if (!moved) continue;
			Array &arrays = out.arrays[tri.surf];
			PackedVector3Array verts = arrays[Mesh::ARRAY_VERTEX];
			PackedVector2Array uv = arrays[Mesh::ARRAY_TEX_UV];
			PackedVector2Array uv2 = arrays[Mesh::ARRAY_TEX_UV2];
			Vector2 uv0[3], uv20[3];
			for (int c = 0; c < 3; c++) {
				uv0[c] = uv.is_empty() ? Vector2() : uv[tri.corner[c]];
				uv20[c] = uv2.is_empty() ? Vector2() : uv2[tri.corner[c]];
			}
			Transform3D to_local = m.surfs[tri.surf].xform.affine_inverse();
			for (int c = 0; c < 3; c++) {
				Vector3 w = bary(orig[t][0], orig[t][1], orig[t][2], q[c]);
				verts.set(tri.corner[c], to_local.xform(q[c]));
				if (!uv.is_empty()) uv.set(tri.corner[c], uv0[0] * w.x + uv0[1] * w.y + uv0[2] * w.z);
				if (!uv2.is_empty()) uv2.set(tri.corner[c], uv20[0] * w.x + uv20[1] * w.y + uv20[2] * w.z);
				tri.p[c] = q[c];
			}
			arrays[Mesh::ARRAY_VERTEX] = verts;
			if (!uv.is_empty()) arrays[Mesh::ARRAY_TEX_UV] = uv;
			if (!uv2.is_empty()) arrays[Mesh::ARRAY_TEX_UV2] = uv2;
			out.touched[tri.surf] = true;
		}
	}

	// The round along each corner: each side lays its half, from its own moved edge to the corner's
	// middle, in its own texture and lightmap, and the halves meet in the middle.
	const int STEPS = 2;  // segments in each half of the round
	// Each half's end profile where a line ends, by the corner point, for closing where bevels meet.
	struct Profile {
		std::vector<Vector3> pts, normals;
		int tri, line;
		Vector3 face_n;
		Vector3 corner, into;  // the corner's end, and the way along it into the rest of the round
	};
	std::map<std::tuple<int64_t, int64_t, int64_t>, std::vector<Profile>> corner_ends;
	auto key_of = [&](const Vector3 &p) {
		const double q = eps * 2.0;
		return std::make_tuple((int64_t)std::llround(p.x / q), (int64_t)std::llround(p.y / q), (int64_t)std::llround(p.z / q));
	};
	auto emit_tri = [&](int line, const Tri &from, const Vector3 o[3], Vector3 a, Vector3 b, Vector3 c,
			Vector3 na, Vector3 nb, Vector3 nc, const Vector3 &facing) {
		// Clockwise from the front, as Godot draws.
		Vector3 n = (c - a).cross(b - a);
		if (n.length_squared() < 1e-14f) return;
		if (n.dot(facing) < 0.0f) {
			std::swap(b, c);
			std::swap(nb, nc);
		}
		// The texture and lightmap where the face had them, before it moved.
		const Array &arrays = m.arrays[from.surf];
		add_vertex(m, out.extra[from.surf], arrays, from, o, a, na);
		add_vertex(m, out.extra[from.surf], arrays, from, o, b, nb);
		add_vertex(m, out.extra[from.surf], arrays, from, o, c, nc);
		out.touched[from.surf] = true;
		Tri made;
		made.p[0] = a;
		made.p[1] = b;
		made.p[2] = c;
		made.n = (c - a).cross(b - a).normalized();
		made.surf = from.surf;
		out.result.push_back(made);
		out.owner.push_back(line);
	};
	// The faces as they now stand, for the check for cracks.
	for (int t = 0; t < (int)tris.size(); t++) {
		Vector3 n = (tris[t].p[2] - tris[t].p[0]).cross(tris[t].p[1] - tris[t].p[0]);
		if (n.length_squared() < 1e-14f) continue;
		Tri made = tris[t];
		made.n = n.normalized();
		out.result.push_back(made);
		out.owner.push_back(-1 - region[t]);
	}
	for (int li = 0; li < (int)lines.size(); li++) {
		const Line &l = lines[li];
		if (!l.on) continue;
		const Line &p = lines[l.partner];
		for (int ei : l.segs) {
			const Edge &e = m.edges[ei];
			const Tri &from = tris[e.tri];
			Vector3 o[3] = { orig[e.tri][0], orig[e.tri][1], orig[e.tri][2] };
			Vector3 ends[2] = { e.a, e.b };
			std::vector<Vector3> prof[2], nrm[2];
			for (int k = 0; k < 2; k++) {
				Vector3 pa, pb;
				move(l.region, ends[k], pa);
				move(p.region, ends[k], pb);
				for (int s = 0; s <= STEPS; s++) {
					float t = 0.5f * s / STEPS;
					// A round tangent to both faces: a quadratic from this side's edge, by the corner,
					// to the other's.
					prof[k].push_back(pa * (1 - t) * (1 - t) + ends[k] * 2.0f * t * (1 - t) + pb * t * t);
					nrm[k].push_back((l.n * (1 - t) + l.other_n * t).normalized());
				}
			}
			for (int s = 0; s < STEPS; s++) {
				Vector3 facing = (nrm[0][s] + nrm[0][s + 1]).normalized();
				emit_tri(li, from, o, prof[0][s], prof[1][s], prof[1][s + 1], nrm[0][s], nrm[1][s], nrm[1][s + 1], facing);
				emit_tri(li, from, o, prof[0][s], prof[1][s + 1], prof[0][s + 1], nrm[0][s], nrm[1][s + 1], nrm[0][s + 1], facing);
			}
			out.strips++;
			for (int k = 0; k < 2; k++) {
				float u = l.dir.dot(ends[k]);
				if (std::abs(u - l.umin) > eps && std::abs(u - l.umax) > eps) continue;
				Profile pr;
				pr.pts = prof[k];
				pr.normals = nrm[k];
				pr.tri = e.tri;
				pr.line = li;
				pr.face_n = l.n;
				pr.corner = ends[k];
				pr.into = std::abs(u - l.umin) <= eps ? l.dir : -l.dir;
				corner_ends[key_of(ends[k])].push_back(pr);
			}
		}
	}
	// Where three bevels meet (a box's corner), the halves' ends leave a hole: a fan closes it.
	for (auto &[key, ends] : corner_ends) {
		if (ends.size() == 2) {
			// One corner ends here, against a face that the compiler cut to the corner's old edge (a
			// floor under a pillar has a hole just its shape): the round's end, in that face's plane,
			// is capped from its curve to where the corner was, facing along the round.
			for (const Profile &pr : ends) {
				const Tri &from = tris[pr.tri];
				Vector3 o[3] = { orig[pr.tri][0], orig[pr.tri][1], orig[pr.tri][2] };
				for (size_t s = 0; s + 1 < pr.pts.size(); s++) {
					Vector3 n = (pr.pts[s + 1] - pr.corner).cross(pr.pts[s] - pr.corner);
					if (n.length_squared() < 1e-14f) continue;
					n = n.normalized();
					if (n.dot(pr.into) < 0.0f) n = -n;
					emit_tri(pr.line, from, o, pr.corner, pr.pts[s], pr.pts[s + 1], n, n, n, n);
				}
			}
			continue;
		}
		if (ends.size() < 6) continue;  // three corners, each from both sides
		Vector3 centre, outward;
		int count = 0;
		for (const Profile &pr : ends) {
			for (const Vector3 &q : pr.pts) {
				centre += q;
				count++;
			}
			outward += pr.face_n;
		}
		centre /= (float)count;
		outward = outward.normalized();
		for (const Profile &pr : ends) {
			const Tri &from = tris[pr.tri];
			Vector3 o[3] = { orig[pr.tri][0], orig[pr.tri][1], orig[pr.tri][2] };
			for (size_t s = 0; s + 1 < pr.pts.size(); s++) {
				emit_tri(pr.line, from, o, centre, pr.pts[s], pr.pts[s + 1], outward, pr.normals[s], pr.normals[s + 1], outward);
			}
		}
		out.patches++;
	}
		return out;
	};

	// Any crack a round leaves (the faces around it don't meet it after all) leaves that corner
	// sharp instead: the cracks are found as the edges nothing closes that weren't open before.
	validate();
	std::unordered_map<int64_t, bool> open_before;
	auto mid_key = [&](const Vector3 &q) {
		return cell_key((int)std::llround(q.x * 20.0f), (int)std::llround(q.y * 20.0f), (int)std::llround(q.z * 20.0f));
	};
	for (int ei : open_of(m)) open_before[mid_key((m.edges[ei].a + m.edges[ei].b) * 0.5f)] = true;
	Built built = build();
	for (int attempt = 0; attempt < 8; attempt++) {
		Map now;
		now.surfs = m.surfs;
		now.tris = built.result;
		if (now.tris.empty()) break;
		classify(now);
		bool any_off = false;
		auto off = [&](int li) {
			if (!lines[li].on) return;
			lines[li].on = false;
			if (lines[li].partner >= 0) lines[lines[li].partner].on = false;
			any_off = true;
		};
		for (int ei : open_of(now)) {
			const Edge &e = now.edges[ei];
			const Vector3 mid = (e.a + e.b) * 0.5f;
			if (open_before.count(mid_key(mid))) continue;
			const int owner = built.owner[e.tri];
			if (owner >= 0) {
				off(owner);
				continue;
			}
			auto it = region_lines.find(-1 - owner);
			if (it == region_lines.end()) continue;
			bool near = false;
			for (int li : it->second) {
				const Line &l = lines[li];
				if (!l.on) continue;
				Vector3 seg = l.pmax - l.pmin;
				float f = CLAMP((mid - l.pmin).dot(seg) / MAX(seg.length_squared(), 1e-12f), 0.0f, 1.0f);
				if (mid.distance_to(l.pmin + seg * f) < 0.3f) {
					off(li);
					near = true;
				}
			}
			if (!near) {
				// Not by any one corner: the region keeps all its edges.
				for (int li : it->second) off(li);
			}
		}
		if (!any_off) break;
		validate();
		built = build();
	}

	bool any = false;
	for (bool t : built.touched) any |= t;
	if (!any) return 0;
	// Append the rounds to their surfaces and write the meshes.
	for (size_t s = 0; s < m.surfs.size(); s++) {
		const Extra &x = built.extra[s];
		if (x.verts.is_empty()) continue;
		Array &arrays = built.arrays[s];
		PackedVector3Array v = arrays[Mesh::ARRAY_VERTEX];
		v.append_array(x.verts);
		arrays[Mesh::ARRAY_VERTEX] = v;
		if (arrays[Mesh::ARRAY_NORMAL].get_type() != Variant::NIL) {
			PackedVector3Array n = arrays[Mesh::ARRAY_NORMAL];
			n.append_array(x.normals);
			arrays[Mesh::ARRAY_NORMAL] = n;
		}
		if (arrays[Mesh::ARRAY_TANGENT].get_type() != Variant::NIL) {
			PackedFloat32Array t = arrays[Mesh::ARRAY_TANGENT];
			t.append_array(x.tangents);
			arrays[Mesh::ARRAY_TANGENT] = t;
		}
		if (arrays[Mesh::ARRAY_TEX_UV].get_type() != Variant::NIL) {
			PackedVector2Array u = arrays[Mesh::ARRAY_TEX_UV];
			u.append_array(x.uvs);
			arrays[Mesh::ARRAY_TEX_UV] = u;
		}
		if (arrays[Mesh::ARRAY_TEX_UV2].get_type() != Variant::NIL) {
			PackedVector2Array u = arrays[Mesh::ARRAY_TEX_UV2];
			u.append_array(x.uv2s);
			arrays[Mesh::ARRAY_TEX_UV2] = u;
		}
		if (arrays[Mesh::ARRAY_COLOR].get_type() != Variant::NIL) {
			PackedColorArray c = arrays[Mesh::ARRAY_COLOR];
			c.append_array(x.colors);
			arrays[Mesh::ARRAY_COLOR] = c;
		}
	}
	m.arrays = built.arrays;
	write(m, nullptr);
	Dictionary info;
	info["strips"] = built.strips;
	info["corners"] = built.patches;
	info["width"] = width;
	root->set_meta("goldsrc_bevel", info);
	return built.strips;
}

int GoldSrcEdges::annotate(Node *root, float reach) {
	ERR_FAIL_NULL_V(root, 0);
	ERR_FAIL_COND_V_MSG(!root->is_inside_tree(), 0, "GoldSrcEdges.annotate: the map must be in the tree.");
	Map m;
	if (!gather(root, m)) return 0;
	classify(m);
	const float eps_line = m.eps;
	std::vector<Tri> &tris = m.tris;
	std::vector<Edge> &edges = m.edges;

	root->set_meta("goldsrc_edges", edges_info(m));

	// Each region's real edges, and each triangle's nearest few of them.
	std::unordered_map<int, std::vector<int>> region_edges;
	std::unordered_map<int, std::vector<int>> region_tris;
	for (int i = 0; i < (int)edges.size(); i++) {
		if (edges[i].kind != 0) region_edges[m.regions.find(edges[i].tri)].push_back(i);
	}
	for (int t = 0; t < (int)tris.size(); t++) region_tris[m.regions.find(t)].push_back(t);

	// Per surface vertex: four slots of vec4.
	std::vector<std::vector<float>> custom(m.surfs.size() * 4);
	for (size_t s = 0; s < m.surfs.size(); s++) {
		int count = PackedVector3Array(m.arrays[s][Mesh::ARRAY_VERTEX]).size();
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
			const Surf &sf = m.surfs[tri.surf];
			if (!sf.output) continue;
			std::vector<Pick> picks;
			for (int ei : elist) {
				const Edge &e = edges[ei];
				Vector3 inward = inward_of(m, e);
				float dmin = 1e30f, umin = 1e30f, umax = -1e30f;
				for (int c = 0; c < 3; c++) {
					Vector3 r = tri.p[c] - e.a;
					dmin = MIN(dmin, r.dot(inward));
					float u = r.dot(e.dir);
					umin = MIN(umin, u);
					umax = MAX(umax, u);
				}
				// Out of reach, across the edge's line (a region that is not convex), or beside it.
				if (dmin > reach || dmin < -eps_line * 4.0f || umax <= 0.0f || umin >= e.len) continue;
				picks.push_back({ MAX(dmin, 0.0f), ei });
			}
			if (picks.empty()) continue;
			std::sort(picks.begin(), picks.end(), [](const Pick &x, const Pick &y) { return x.score < y.score; });
			Basis to_local = sf.xform.basis.inverse();
			for (int slot = 0; slot < 4 && slot < (int)picks.size(); slot++) {
				const Edge &e = edges[picks[slot].edge];
				Vector3 inward = inward_of(m, e);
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
	return write(m, &custom);
}
