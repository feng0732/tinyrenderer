#pragma once
#include <string>
#include <vector>
#include "geometry.h"
#include "tgaimage.h"

class Model {
    // A render vertex is the identity (position, texture coordinate, normal) used by a
    // triangle corner. Two corners share an assembled vertex only if all three indices
    // match, so a seam (same position, different uv/normal) produces distinct vertices.
    struct Vertex {
        vec4 pos = {0,0,0,1};
        vec2 uv  = {0,0};
        vec4 nrm = {0,0,1,0};
    };
    std::vector<Vertex> vertices = {}; // unique (v,vt,vn) triples in first-use order
    std::vector<int>    tris     = {}; // 3 assembled vertex indices per triangle, file order
    TGAImage diffusemap  = {};         // diffuse color texture
    TGAImage normalmap   = {};         // normal map texture
    TGAImage specularmap = {};         // specular texture
public:
    explicit Model(const std::string filename);
    int nverts() const; // number of assembled vertices (position+uv+normal combinations)
    int nfaces() const; // number of triangles, after polygon triangulation
    vec4 vert(const int i) const;                          // 0 <= i < nverts()
    vec4 vert(const int iface, const int nthvert) const;   // 0 <= iface < nfaces(), 0 <= nthvert < 3
    vec4 normal(const int iface, const int nthvert) const; // normal coming from the "vn x y z" entries in the .obj file
    vec4 normal(const vec2 &uv) const;                     // normal vector from the normal map texture
    vec2 uv(const int iface, const int nthvert) const;     // uv coordinates of triangle corners
    const TGAImage& diffuse() const;
    const TGAImage& specular() const;

};
