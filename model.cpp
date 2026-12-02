#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>
#include "model.h"

namespace {

// One corner as written in an .obj face. Resolved indices are 0-based into the
// vertex/texcoord/normal tables that existed at the moment the face line was
// parsed. Presence is tracked separately from the index: a relative index of
// -1 is a valid reference to the last element, not an absent attribute.
struct Corner {
    int  v  = -1;       // position index, 0-based
    int  vt = -1;       // texture coordinate index, 0-based
    int  vn = -1;       // normal index, 0-based
    bool has_vt = false;
    bool has_vn = false;
};

struct CornerKey {
    int v, vt, vn;
    bool operator==(const CornerKey &o) const { return v==o.v && vt==o.vt && vn==o.vn; }
};

struct CornerKeyHash {
    std::size_t operator()(const CornerKey &k) const {
        std::size_t h = std::hash<int>()(k.v);
        h ^= std::hash<int>()(k.vt) + 0x9e3779b9u + (h<<6) + (h>>2);
        h ^= std::hash<int>()(k.vn) + 0x9e3779b9u + (h<<6) + (h>>2);
        return h;
    }
};

// Parse a slash-separated face corner. Returns false if the token is
// syntactically malformed. Attribute presence is recorded in has_vt/has_vn so
// that an absent attribute is never confused with a valid relative index.
bool tokenize_corner(const std::string &token, Corner &corner) {
    std::vector<std::string> parts;
    std::string part;
    for (char c : token) {
        if (c=='/') { parts.push_back(part); part.clear(); }
        else        { part.push_back(c); }
    }
    parts.push_back(part);

    if (parts.empty() || parts.size()>3) return false;
    if (parts[0].empty()) return false; // position index is mandatory

    constexpr long kMaxIndex = 1000000000L; // keep indices inside int range
    auto parse_long = [](const std::string &s, long &out) {
        if (s.empty()) return false;
        std::istringstream ss(s);
        long value = 0;
        if (!(ss >> value)) return false;
        char trailing = 0;
        if (ss >> trailing) return false; // reject "1x" and similar
        out = value;
        return true;
    };
    auto parse_index = [&](const std::string &s, long &out) {
        return parse_long(s, out) && out!=0 && out>=-kMaxIndex && out<=kMaxIndex;
    };

    long raw = 0;
    if (!parse_index(parts[0], raw)) return false;
    corner.v = static_cast<int>(raw); // still encoded, resolved per-table below

    if (parts.size()>=2 && !parts[1].empty()) {
        if (!parse_index(parts[1], raw)) return false;
        corner.vt     = static_cast<int>(raw);
        corner.has_vt = true;
    }
    if (parts.size()>=3 && !parts[2].empty()) {
        if (!parse_index(parts[2], raw)) return false;
        corner.vn     = static_cast<int>(raw);
        corner.has_vn = true;
    }
    return true;
}

// Resolve an .obj index against the table size current at parse time.
// Positive indices are 1-based; negative indices count back from the most
// recently declared element (-1 is the last one seen so far).
bool resolve_index(int raw, std::size_t count, int &out) {
    if (raw==0) return false;
    long idx = raw>0 ? static_cast<long>(raw)-1
                     : static_cast<long>(count) + raw;
    if (idx<0 || idx>=static_cast<long>(count)) return false;
    out = static_cast<int>(idx);
    return true;
}

std::vector<std::string> split(const std::string &line) {
    std::vector<std::string> tokens;
    std::istringstream iss(line);
    std::string token;
    while (iss >> token) tokens.push_back(token);
    return tokens;
}

} // namespace

Model::Model(const std::string filename) {
    std::ifstream in(filename, std::ifstream::in);
    if (in.fail()) {
        std::cerr << "Error: cannot open " << filename << std::endl;
        return;
    }

    std::vector<vec4> verts;                     // raw positions from the file
    std::vector<vec4> norms;                     // raw normals from the file
    std::vector<vec2> tex;                       // raw texcoords, V flipped for image space
    std::vector<std::vector<Corner>> faces;      // faces in file order, not yet triangulated

    std::string line;
    int lineno = 0;
    while (std::getline(in, line)) {
        lineno++;
        const std::size_t comment = line.find('#');
        if (comment!=std::string::npos) line.erase(comment);
        std::vector<std::string> tok = split(line);
        if (tok.empty()) continue;

        if (tok[0]=="v") {
            vec4 v = {0,0,0,1};
            std::istringstream iss(line);
            std::string tag;
            iss >> tag;
            if (!(iss >> v[0] >> v[1] >> v[2])) {
                std::cerr << "Warning: malformed vertex at line " << lineno << ", using defaults" << std::endl;
                v = {0,0,0,1};
            } else if (tok.size()==5) {
                // Exactly x y z w: honour the optional homogeneous coordinate.
                if (!(iss >> v[3])) v[3] = 1;
            }
            // Otherwise keep w=1. Some exporters append nonstandard RGB values
            // (x y z r g b); those must not be mistaken for a homogeneous w.
            verts.push_back(v);
        } else if (tok[0]=="vn") {
            vec4 n = {0,0,1,0};
            std::istringstream iss(line);
            std::string tag;
            iss >> tag;
            if (!(iss >> n[0] >> n[1] >> n[2])) {
                std::cerr << "Warning: malformed normal at line " << lineno << ", using default +Z" << std::endl;
                n = {0,0,1,0};
            } else if (norm(n)<=0.) {
                std::cerr << "Warning: zero-length normal at line " << lineno << ", using default +Z" << std::endl;
                n = {0,0,1,0};
            } else {
                n = normalized(n);
            }
            norms.push_back(n);
        } else if (tok[0]=="vt") {
            vec2 uv = {0,0};
            std::istringstream iss(line);
            std::string tag;
            iss >> tag;
            if (!(iss >> uv[0])) {
                std::cerr << "Warning: malformed texture coordinate at line " << lineno << ", using defaults" << std::endl;
                uv = {0,0};
            } else if (!(iss >> uv[1])) {
                uv[1] = 0; // optional V component defaults to 0
            }
            tex.push_back({uv.x, 1-uv.y}); // flip V to match image space
        } else if (tok[0]=="f") {
            std::vector<Corner> corners;
            bool valid = true;
            for (std::size_t i=1; i<tok.size() && valid; i++) {
                Corner c;
                if (!tokenize_corner(tok[i], c)) { valid = false; break; }

                int resolved = -1;
                if (!resolve_index(c.v, verts.size(), resolved)) { valid = false; break; }
                c.v = resolved;
                if (c.has_vt) {
                    if (!resolve_index(c.vt, tex.size(), resolved)) { valid = false; break; }
                    c.vt = resolved;
                }
                if (c.has_vn) {
                    if (!resolve_index(c.vn, norms.size(), resolved)) { valid = false; break; }
                    c.vn = resolved;
                }
                corners.push_back(c);
            }
            if (!valid || corners.size()<3) {
                std::cerr << "Warning: rejecting invalid face at line " << lineno << std::endl;
                continue;
            }
            faces.push_back(std::move(corners));
        }
    }

    // Assemble render vertices. Identity is the full (v,vt,vn) triple, so seams
    // with equal positions but different uv or normal stay distinct; identical
    // triples anywhere in the file reuse the same assembled vertex.
    std::unordered_map<CornerKey,int,CornerKeyHash> lookup;
    auto assemble = [&](const Corner &c) -> int {
        CornerKey key{c.v, c.vt, c.vn};
        auto it = lookup.find(key);
        if (it!=lookup.end()) return it->second;

        Vertex vertex;
        vertex.pos = verts[c.v];
        vertex.uv  = c.has_vt ? tex[c.vt]  : vec2{0,0};      // explicit default
        vertex.nrm = c.has_vn ? norms[c.vn] : vec4{0,0,1,0}; // explicit default
        const int index = static_cast<int>(vertices.size());
        vertices.push_back(vertex);
        lookup.emplace(key, index);
        return index;
    };

    // Fan triangulation preserves both winding and file order. Every polygon
    // with n corners yields n-2 stable triangles sharing the first corner.
    for (const std::vector<Corner> &face : faces) {
        for (std::size_t i=1; i+1<face.size(); i++) {
            tris.push_back(assemble(face[0]));
            tris.push_back(assemble(face[i]));
            tris.push_back(assemble(face[i+1]));
        }
    }

    std::cerr << "# v# " << nverts() << " f# " << nfaces() << std::endl;

    auto load_texture = [&filename](const std::string suffix, TGAImage &img) {
        size_t dot = filename.find_last_of(".");
        if (dot==std::string::npos) return;
        std::string texfile = filename.substr(0,dot) + suffix;
        std::cerr << "texture file " << texfile << " loading " << (img.read_tga_file(texfile.c_str()) ? "ok" : "failed") << std::endl;
    };
    load_texture("_diffuse.tga",    diffusemap );
    load_texture("_nm_tangent.tga", normalmap);
    load_texture("_spec.tga",       specularmap);
}

int Model::nverts() const { return static_cast<int>(vertices.size()); }
int Model::nfaces() const { return static_cast<int>(tris.size()/3); }

vec4 Model::vert(const int i) const {
    return vertices[i].pos;
}

vec4 Model::vert(const int iface, const int nthvert) const {
    return vertices[tris[iface*3+nthvert]].pos;
}

vec4 Model::normal(const int iface, const int nthvert) const {
    return vertices[tris[iface*3+nthvert]].nrm;
}

vec4 Model::normal(const vec2 &uv) const {
    TGAColor c = normalmap.get(uv[0]*normalmap.width(), uv[1]*normalmap.height());
    return normalized(vec4{(double)c[2],(double)c[1],(double)c[0],0}*2./255. - vec4{1,1,1,0});
}

vec2 Model::uv(const int iface, const int nthvert) const {
    return vertices[tris[iface*3+nthvert]].uv;
}

const TGAImage& Model::diffuse()  const { return diffusemap;  }
const TGAImage& Model::specular() const { return specularmap; }
