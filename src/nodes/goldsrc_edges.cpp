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
#include <cmath>
#include <cstdint>
#include <cstring>
#include <numeric>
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

} // namespace

void GoldSrcEdges::_bind_methods() {
	ClassDB::bind_static_method("GoldSrcEdges", D_METHOD("annotate", "root", "reach"), &GoldSrcEdges::annotate);
	ClassDB::bind_static_method("GoldSrcEdges", D_METHOD("light", "root", "points", "normals"), &GoldSrcEdges::light);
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
