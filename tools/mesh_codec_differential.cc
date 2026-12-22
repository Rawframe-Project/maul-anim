// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The mesh codecs' differential: the time and instructions of decoding
// Draco and meshopt streams against Google's decoder and meshoptimizer's
// scalar one. The streams are made here with the references' encoders from
// one surface, a cylinder of 256 x 256 quads as a skin's primitive holds
// it, its triangles row by row and in the vertex cache's order; or, given
// files, are those: Draco streams such as test/data/draco's. Both sides
// decode every stream first and their results are compared: faces and
// each point's values for Draco, the bytes for meshopt's streams and
// filters. A difference is printed and fails the run; a filter may differ
// by one unit, as the specification allows, and its largest difference is
// printed.
//
// Each case is then decoded reps times by a side, its memory taken and
// given back each time as a host's import does, and its time a decode and
// its decoded megabytes a second are printed. side 0 runs Maul Anim
// alone, 1 the reference alone, 2 both, and a case's number that case
// alone, so a side's instructions a decode are the difference of two runs
// with different reps.
//
// Built only with MAUL_ANIM_DIFFERENTIAL, against Draco and meshoptimizer
// at their pinned commits; never part of the library.
//
// usage: mesh_codec_differential REPS [SIDE [CASE]]
//        mesh_codec_differential REPS SIDE all FILE.drc...

#include "meshoptimizer.h"

#include "draco/compression/decode.h"
#include "draco/compression/encode.h"
#include "draco/mesh/triangle_soup_mesh_builder.h"

extern "C"
{
#include "gltf_draco.h"
#include "gltf_meshopt.h"
}

#include "bench_clock.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace
{

constexpr int kRows = 256;
constexpr int kColumns = 256;
constexpr float kTau = 6.2831853f;

const maniAllocator kDefault = {};

struct Vertex
{
    float position[3];
    float normal[3];
    float uv[2];
    uint16_t joints[4];
    float weights[4];
};

// The surface: a cylinder whose radius ripples, the texture coordinates
// cut along the wrap, each vertex once a row and column.
struct Surface
{
    std::vector<Vertex> vertices;
    std::vector<unsigned int> indices;
};

Surface MakeSurface()
{
    Surface s;
    for (int r = 0; r <= kRows; ++r)
    {
        for (int c = 0; c <= kColumns; ++c)
        {
            Vertex v{};
            float u = static_cast<float>(c) / static_cast<float>(kColumns);
            float h = static_cast<float>(r) / static_cast<float>(kRows);
            float a = kTau * static_cast<float>(c % kColumns) / static_cast<float>(kColumns);
            float radius = 1.0f + 0.1f * std::sin(9.0f * h) * std::cos(5.0f * a);
            v.position[0] = std::cos(a) * radius;
            v.position[1] = 4.0f * h;
            v.position[2] = std::sin(a) * radius;
            v.normal[0] = std::cos(a);
            v.normal[2] = std::sin(a);
            v.uv[0] = u;
            v.uv[1] = h;
            float bone = 15.0f * h;
            int first = std::min(static_cast<int>(bone), 14);
            v.joints[0] = static_cast<uint16_t>(first);
            v.joints[1] = static_cast<uint16_t>(first + 1);
            v.weights[1] = bone - static_cast<float>(first);
            v.weights[0] = 1.0f - v.weights[1];
            s.vertices.push_back(v);
        }
    }
    const auto at = [](int r, int c) { return static_cast<unsigned int>(r * (kColumns + 1) + c); };
    for (int r = 0; r < kRows; ++r)
    {
        for (int c = 0; c < kColumns; ++c)
        {
            unsigned int quad[6] = {at(r, c), at(r, c + 1),     at(r + 1, c + 1),
                                    at(r, c), at(r + 1, c + 1), at(r + 1, c)};
            s.indices.insert(s.indices.end(), quad, quad + 6);
        }
    }
    return s;
}

// The surface's triangles in meshoptimizer's vertex cache order, as an
// exporter leaves them.
Surface CacheOrder(const Surface& s)
{
    Surface out = s;
    meshopt_optimizeVertexCache(out.indices.data(), s.indices.data(), s.indices.size(),
                                s.vertices.size());
    std::vector<Vertex> vertices(s.vertices.size());
    meshopt_optimizeVertexFetch(vertices.data(), out.indices.data(), out.indices.size(),
                                s.vertices.data(), s.vertices.size(), sizeof(Vertex));
    out.vertices = vertices;
    return out;
}

[[noreturn]] void Stop(const char* what)
{
    std::fprintf(stderr, "mesh_codec_differential: %s\n", what);
    std::exit(1);
}

// One stream to decode: a side's decode run and its decoded bytes.
struct Case
{
    std::string name;
    std::vector<uint8_t> stream;
    size_t decodedBytes = 0;
    // Draco when mode is negative, else meshopt's mode.
    int mode = -1;
    // A filter alone: the stream is its input.
    int filter = 0;
    uint32_t count = 0;
    uint32_t stride = 0;
    bool version1 = false;
};

Case DracoCase(const char* name, const Surface& s, int method, int speed)
{
    draco::TriangleSoupMeshBuilder builder;
    int faces = static_cast<int>(s.indices.size() / 3);
    builder.Start(faces);
    int position = builder.AddAttribute(draco::GeometryAttribute::POSITION, 3, draco::DT_FLOAT32);
    int normal = builder.AddAttribute(draco::GeometryAttribute::NORMAL, 3, draco::DT_FLOAT32);
    int uv = builder.AddAttribute(draco::GeometryAttribute::TEX_COORD, 2, draco::DT_FLOAT32);
    int joints = builder.AddAttribute(draco::GeometryAttribute::GENERIC, 4, draco::DT_UINT16);
    int weights = builder.AddAttribute(draco::GeometryAttribute::GENERIC, 4, draco::DT_FLOAT32);
    for (int f = 0; f < faces; ++f)
    {
        const Vertex* v[3];
        for (int k = 0; k < 3; ++k)
        {
            v[k] = &s.vertices[s.indices[static_cast<size_t>(3 * f + k)]];
        }
        draco::FaceIndex face(static_cast<uint32_t>(f));
        builder.SetAttributeValuesForFace(position, face, v[0]->position, v[1]->position,
                                          v[2]->position);
        builder.SetAttributeValuesForFace(normal, face, v[0]->normal, v[1]->normal, v[2]->normal);
        builder.SetAttributeValuesForFace(uv, face, v[0]->uv, v[1]->uv, v[2]->uv);
        builder.SetAttributeValuesForFace(joints, face, v[0]->joints, v[1]->joints, v[2]->joints);
        builder.SetAttributeValuesForFace(weights, face, v[0]->weights, v[1]->weights,
                                          v[2]->weights);
    }
    std::unique_ptr<draco::Mesh> mesh = builder.Finalize();
    draco::Encoder encoder;
    encoder.SetEncodingMethod(method);
    encoder.SetSpeedOptions(speed, speed);
    encoder.SetAttributeQuantization(draco::GeometryAttribute::POSITION, 14);
    encoder.SetAttributeQuantization(draco::GeometryAttribute::NORMAL, 10);
    encoder.SetAttributeQuantization(draco::GeometryAttribute::TEX_COORD, 12);
    encoder.SetAttributeQuantization(draco::GeometryAttribute::GENERIC, 12);
    draco::EncoderBuffer buffer;
    if (mesh == nullptr || !encoder.EncodeMeshToBuffer(*mesh, &buffer).ok())
    {
        Stop("Draco's encoder refused the surface");
    }
    const uint8_t* data = reinterpret_cast<const uint8_t*>(buffer.data());
    Case c;
    c.name = name;
    c.stream.assign(data, data + buffer.size());
    return c;
}

// A vertex as a quantized primitive interleaves it, 16 bytes: position as
// three 16-bit values and padding, normal as four 8-bit, texture
// coordinates as two 16-bit.
std::vector<uint8_t> Interleaved(const Surface& s)
{
    std::vector<uint8_t> out(s.vertices.size() * 16);
    for (size_t i = 0; i < s.vertices.size(); ++i)
    {
        const Vertex& v = s.vertices[i];
        uint16_t position[4] = {0, 0, 0, 0};
        for (int k = 0; k < 3; ++k)
        {
            position[k] =
                static_cast<uint16_t>(meshopt_quantizeUnorm((v.position[k] + 1.2f) / 5.4f, 14));
        }
        int8_t normal[4] = {0, 0, 0, 0};
        for (int k = 0; k < 3; ++k)
        {
            normal[k] = static_cast<int8_t>(meshopt_quantizeSnorm(v.normal[k], 8));
        }
        uint16_t uv[2] = {static_cast<uint16_t>(meshopt_quantizeUnorm(v.uv[0], 12)),
                          static_cast<uint16_t>(meshopt_quantizeUnorm(v.uv[1], 12))};
        std::memcpy(&out[16 * i], position, 8);
        std::memcpy(&out[16 * i + 8], normal, 4);
        std::memcpy(&out[16 * i + 12], uv, 4);
    }
    return out;
}

Case MeshoptAttributes(const char* name, const std::vector<uint8_t>& data, uint32_t count,
                       uint32_t stride, int version)
{
    Case c;
    c.name = name;
    c.mode = maniMeshoptAttributes;
    c.count = count;
    c.stride = stride;
    c.version1 = version == 1;
    c.stream.resize(meshopt_encodeVertexBufferBound(count, stride));
    c.stream.resize(meshopt_encodeVertexBufferLevel(c.stream.data(), c.stream.size(), data.data(),
                                                    count, stride, 2, version));
    c.decodedBytes = data.size();
    return c;
}

Case MeshoptIndices(const char* name, const Surface& s, maniMeshoptMode mode)
{
    Case c;
    c.name = name;
    c.mode = mode;
    c.count = static_cast<uint32_t>(s.indices.size());
    c.stride = 4;
    size_t vertices = s.vertices.size();
    if (mode == maniMeshoptTriangles)
    {
        c.stream.resize(meshopt_encodeIndexBufferBound(s.indices.size(), vertices));
        c.stream.resize(meshopt_encodeIndexBuffer(c.stream.data(), c.stream.size(),
                                                  s.indices.data(), s.indices.size()));
    }
    else
    {
        c.stream.resize(meshopt_encodeIndexSequenceBound(s.indices.size(), vertices));
        c.stream.resize(meshopt_encodeIndexSequence(c.stream.data(), c.stream.size(),
                                                    s.indices.data(), s.indices.size()));
    }
    c.decodedBytes = s.indices.size() * 4;
    return c;
}

// A filter's input, from the surface's normals (octahedral), rotations
// about its axis (quaternion), positions (exponential) or texture
// coordinates (colour).
Case MeshoptFilter(const char* name, const Surface& s, maniMeshoptFilter filter, uint32_t stride)
{
    Case c;
    c.name = name;
    c.mode = maniMeshoptAttributes;
    c.filter = filter;
    c.count = static_cast<uint32_t>(s.vertices.size());
    c.stride = stride;
    c.stream.resize(s.vertices.size() * stride);
    c.decodedBytes = c.stream.size();
    std::vector<float> v;
    for (const Vertex& p : s.vertices)
    {
        float half = 0.5f * std::atan2(p.normal[2], p.normal[0]);
        switch (filter)
        {
        case maniMeshoptOctahedral:
            v.insert(v.end(), {p.normal[0], p.normal[1], p.normal[2], 0.0f});
            break;
        case maniMeshoptQuaternion:
            v.insert(v.end(), {0.0f, std::sin(half), 0.0f, std::cos(half)});
            break;
        case maniMeshoptExponential:
            v.insert(v.end(), {p.position[0], p.position[1], p.position[2]});
            break;
        default:
            v.insert(v.end(), {p.uv[0], p.uv[1], 0.5f, 1.0f});
            break;
        }
    }
    switch (filter)
    {
    case maniMeshoptOctahedral:
        meshopt_encodeFilterOct(c.stream.data(), c.count, stride, 8, v.data());
        break;
    case maniMeshoptQuaternion:
        meshopt_encodeFilterQuat(c.stream.data(), c.count, stride, 14, v.data());
        break;
    case maniMeshoptExponential:
        meshopt_encodeFilterExp(c.stream.data(), c.count, stride, 15, v.data(),
                                meshopt_EncodeExpSharedVector);
        break;
    default:
        meshopt_encodeFilterColor(c.stream.data(), c.count, stride, 8, v.data());
        break;
    }
    return c;
}

bool OursMeshopt(const Case& c, uint8_t* out)
{
    if (c.filter != 0)
    {
        std::memcpy(out, c.stream.data(), c.stream.size());
        maniMeshoptApplyFilter(out, c.count, c.stride, static_cast<maniMeshoptFilter>(c.filter));
        return true;
    }
    return maniMeshoptDecode(out, c.count, c.stride, static_cast<maniMeshoptMode>(c.mode),
                             c.version1, c.stream.data(), c.stream.size());
}

bool TheirsMeshopt(const Case& c, uint8_t* out)
{
    const uint8_t* in = c.stream.data();
    size_t size = c.stream.size();
    switch (c.filter)
    {
    case maniMeshoptNone:
        break;
    case maniMeshoptOctahedral:
        std::memcpy(out, in, size);
        meshopt_decodeFilterOct(out, c.count, c.stride);
        return true;
    case maniMeshoptQuaternion:
        std::memcpy(out, in, size);
        meshopt_decodeFilterQuat(out, c.count, c.stride);
        return true;
    case maniMeshoptExponential:
        std::memcpy(out, in, size);
        meshopt_decodeFilterExp(out, c.count, c.stride);
        return true;
    default:
        std::memcpy(out, in, size);
        meshopt_decodeFilterColor(out, c.count, c.stride);
        return true;
    }
    switch (c.mode)
    {
    case maniMeshoptAttributes:
        return meshopt_decodeVertexBuffer(out, c.count, c.stride, in, size) == 0;
    case maniMeshoptTriangles:
        return meshopt_decodeIndexBuffer(out, c.count, c.stride, in, size) == 0;
    default:
        return meshopt_decodeIndexSequence(out, c.count, c.stride, in, size) == 0;
    }
}

std::unique_ptr<draco::Mesh> TheirsDraco(const Case& c)
{
    draco::DecoderBuffer in;
    in.Init(reinterpret_cast<const char*>(c.stream.data()), c.stream.size());
    draco::Decoder decoder;
    auto decoded = decoder.DecodeMeshFromBuffer(&in);
    return decoded.ok() ? std::move(decoded).value() : nullptr;
}

bool OursDraco(const Case& c, maniArena* arena, maniDracoMesh* mesh)
{
    return maniDracoDecode(arena, c.stream.data(), c.stream.size(), UINT32_MAX, UINT32_MAX, mesh) ==
           maniDracoDone;
}

// What differs between the two decodings of a Draco stream, NULL for
// nothing; its decoded bytes set.
const char* DracoDifference(const maniDracoMesh& ours, const draco::Mesh& theirs, Case* c)
{
    if (ours.faceCount != theirs.num_faces() || ours.pointCount != theirs.num_points() ||
        ours.attributeCount != static_cast<uint32_t>(theirs.num_attributes()))
    {
        return "the counts";
    }
    c->decodedBytes = 12 * static_cast<size_t>(ours.faceCount);
    for (uint32_t f = 0; f < ours.faceCount; ++f)
    {
        const draco::Mesh::Face& face = theirs.face(draco::FaceIndex(f));
        for (uint32_t k = 0; k < 3; ++k)
        {
            if (ours.faces[3 * f + k] != face[k].value())
            {
                return "a face";
            }
        }
    }
    for (uint32_t a = 0; a < ours.attributeCount; ++a)
    {
        const maniDracoAttribute& x = ours.attributes[a];
        const draco::PointAttribute* y = theirs.attribute(static_cast<int>(a));
        size_t size = static_cast<size_t>(x.components) * maniDracoTypeSize(x.dataType);
        if (x.uniqueId != y->unique_id() || size != static_cast<size_t>(y->byte_stride()))
        {
            return "an attribute's description";
        }
        for (uint32_t p = 0; p < ours.pointCount; ++p)
        {
            uint32_t value = x.pointToValue != nullptr ? x.pointToValue[p] : p;
            const uint8_t* reference = y->GetAddress(y->mapped_index(draco::PointIndex(p)));
            if (std::memcmp(x.values + size * value, reference, size) != 0)
            {
                return "a point's value";
            }
        }
        c->decodedBytes += size * x.valueCount;
    }
    return nullptr;
}

bool SameDraco(Case* c)
{
    maniArena arena = maniArenaMake(&kDefault);
    maniDracoMesh ours = {};
    std::unique_ptr<draco::Mesh> theirs = TheirsDraco(*c);
    const char* difference = "a side refuses it";
    if (OursDraco(*c, &arena, &ours) && theirs != nullptr)
    {
        difference = DracoDifference(ours, *theirs, c);
    }
    if (difference != nullptr)
    {
        std::printf("%s: %s\n", c->name.c_str(), difference);
    }
    maniArenaRelease(&arena);
    return difference == nullptr;
}

// The two decodings of a meshopt stream or filter compared.
bool SameMeshopt(const Case& c)
{
    std::vector<uint8_t> ours(c.decodedBytes);
    std::vector<uint8_t> theirs(c.decodedBytes);
    if (!OursMeshopt(c, ours.data()) || !TheirsMeshopt(c, theirs.data()))
    {
        return false;
    }
    if (c.filter == maniMeshoptNone || c.filter == maniMeshoptExponential)
    {
        return ours == theirs;
    }
    // A component of 8 or 16 bits: the strides here are 4 and 8.
    int largest = 0;
    for (size_t i = 0; i < ours.size(); i += c.stride / 4)
    {
        int16_t x = 0;
        int16_t y = 0;
        if (c.stride == 8)
        {
            std::memcpy(&x, &ours[i], 2);
            std::memcpy(&y, &theirs[i], 2);
        }
        else if (c.filter == maniMeshoptColor)
        {
            x = ours[i];
            y = theirs[i];
        }
        else
        {
            x = static_cast<int8_t>(ours[i]);
            y = static_cast<int8_t>(theirs[i]);
        }
        largest = std::max(largest, std::abs(static_cast<int>(x) - static_cast<int>(y)));
    }
    std::printf("%s: at most %d unit from meshoptimizer's\n", c.name.c_str(), largest);
    return largest <= 1;
}

// Seconds for reps decodes of a case by one side.
double Decodes(const Case& c, int side, long reps)
{
    double start = BenchSeconds();
    for (long r = 0; r < reps; ++r)
    {
        bool decoded = false;
        if (c.mode < 0 && side == 0)
        {
            maniArena arena = maniArenaMake(&kDefault);
            maniDracoMesh mesh = {};
            decoded = OursDraco(c, &arena, &mesh);
            maniArenaRelease(&arena);
        }
        else if (c.mode < 0)
        {
            decoded = TheirsDraco(c) != nullptr;
        }
        else
        {
            std::unique_ptr<uint8_t[]> out(new uint8_t[c.decodedBytes]);
            decoded = side == 0 ? OursMeshopt(c, out.get()) : TheirsMeshopt(c, out.get());
        }
        if (!decoded)
        {
            Stop("a decode that passed before failed");
        }
    }
    return BenchSeconds() - start;
}

// One case compared, then timed; false when the two sides differ.
bool Run(Case* c, size_t index, long reps, int only)
{
    bool equal = c->mode < 0 ? SameDraco(c) : SameMeshopt(*c);
    if (!equal)
    {
        std::printf("MISMATCH %s\n", c->name.c_str());
        return false;
    }
    std::printf("%zu %s: %zu bytes from %zu", index, c->name.c_str(), c->decodedBytes,
                c->stream.size());
    for (int side = 0; side < 2; ++side)
    {
        if (reps > 0 && (only == side || only == 2))
        {
            double seconds = Decodes(*c, side, reps) / static_cast<double>(reps);
            std::printf("; %s %.1f us, %.0f MB/s", side == 0 ? "Maul Anim" : "reference",
                        seconds * 1e6, static_cast<double>(c->decodedBytes) / seconds / 1e6);
        }
    }
    std::printf("\n");
    return true;
}

// A Draco stream of a file.
Case DracoFile(const char* path)
{
    Case c;
    c.name = path;
    std::FILE* file = std::fopen(path, "rb");
    if (file == nullptr)
    {
        Stop("a file does not open");
    }
    uint8_t block[4096];
    for (size_t n = std::fread(block, 1, sizeof block, file); n > 0;
         n = std::fread(block, 1, sizeof block, file))
    {
        c.stream.insert(c.stream.end(), block, block + n);
    }
    std::fclose(file);
    return c;
}

} // namespace

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        std::fprintf(stderr,
                     "usage: mesh_codec_differential REPS [SIDE [CASE | all FILE.drc...]]\n");
        return 2;
    }
    long reps = std::strtol(argv[1], nullptr, 10);
    int only = argc > 2 ? static_cast<int>(std::strtol(argv[2], nullptr, 10)) : 2;
    if (argc > 4)
    {
        bool filesSame = true;
        for (int f = 4; f < argc; ++f)
        {
            Case c = DracoFile(argv[f]);
            filesSame = Run(&c, static_cast<size_t>(f - 4), reps, only) && filesSame;
        }
        return filesSame ? 0 : 1;
    }
    long chosen = argc > 3 ? std::strtol(argv[3], nullptr, 10) : -1;
    const Surface surface = MakeSurface();
    const std::vector<uint8_t> vertices = Interleaved(surface);
    const uint32_t count = static_cast<uint32_t>(surface.vertices.size());
    // Each case is encoded only when it runs.
    const std::vector<std::function<Case()>> cases = {
        [&]
        {
            return DracoCase("Draco edgebreaker, speed 5", surface,
                             draco::MESH_EDGEBREAKER_ENCODING, 5);
        },
        [&]
        {
            return DracoCase("Draco edgebreaker, speed 0", surface,
                             draco::MESH_EDGEBREAKER_ENCODING, 0);
        },
        [&]
        {
            return DracoCase("Draco sequential, speed 5", surface, draco::MESH_SEQUENTIAL_ENCODING,
                             5);
        },
        [&] { return MeshoptAttributes("meshopt attributes, version 0", vertices, count, 16, 0); },
        [&] { return MeshoptAttributes("meshopt attributes, version 1", vertices, count, 16, 1); },
        [&] { return MeshoptIndices("meshopt triangles", surface, maniMeshoptTriangles); },
        [&] { return MeshoptIndices("meshopt indices", surface, maniMeshoptIndices); },
        [&] { return MeshoptFilter("octahedral filter", surface, maniMeshoptOctahedral, 4); },
        [&] { return MeshoptFilter("quaternion filter", surface, maniMeshoptQuaternion, 8); },
        [&] { return MeshoptFilter("exponential filter", surface, maniMeshoptExponential, 12); },
        [&] { return MeshoptFilter("color filter", surface, maniMeshoptColor, 4); },
        [&]
        {
            return MeshoptIndices("meshopt triangles, cache order", CacheOrder(surface),
                                  maniMeshoptTriangles);
        },
    };
    bool same = true;
    for (size_t i = 0; i < cases.size(); ++i)
    {
        if (chosen >= 0 && static_cast<size_t>(chosen) != i)
        {
            continue;
        }
        Case c = cases[i]();
        same = Run(&c, i, reps, only) && same;
    }
    return same ? 0 : 1;
}
