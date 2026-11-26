#pragma once
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <filesystem>
#include <iterator>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>
#include <openssl/sha.h>
#include <unistd.h>
#include <sys/syscall.h>

using Bytes = std::string;
using State108 = std::array<double,108>;
inline void require(bool ok,const char* message) { if(!ok) throw std::runtime_error(message); }
inline Bytes file_bytes(const std::filesystem::path& path) {
    std::ifstream in(path,std::ios::binary);
    require(bool(in),"READ_OPEN");
    // Read regular artifacts in blocks, including /proc pseudo-files with size 0.
    Bytes result;
    std::array<char,32768> chunk;
    while(in.read(chunk.data(),chunk.size()) || in.gcount())
        result.append(chunk.data(),static_cast<size_t>(in.gcount()));
    require(!in.bad(),"READ_IO"); return result;
}
inline std::string hex_sha(const void* raw,size_t size) {
    unsigned char digest[SHA256_DIGEST_LENGTH]; SHA256(static_cast<const unsigned char*>(raw),size,digest);
    static constexpr char digits[]="0123456789abcdef";
    std::string hex;hex.reserve(64);
    for(auto c:digest) {hex+=digits[c>>4];hex+=digits[c&15];}
    return hex;
}
inline std::string digest(const Bytes& bytes) {return hex_sha(bytes.data(),bytes.size());}
inline Bytes pinned(const std::filesystem::path& path,const char* expected) {
    auto bytes=file_bytes(path);require(digest(bytes)==expected,"ARTIFACT_DIGEST");return bytes;
}
inline pid_t current_thread() {return static_cast<pid_t>(syscall(SYS_gettid));}
struct PairResult {int i;int j;int collision;double distance;};
struct Transform {double r[9];double p[3];};
class Geometry {
    struct Impl; std::unique_ptr<Impl> impl;
public:
    explicit Geometry(const Bytes& frozen_shape_stream);
    ~Geometry();
    void query(const std::array<Transform,17>& tf,PairResult* result);
};
