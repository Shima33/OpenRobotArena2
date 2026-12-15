#pragma once
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace ra2 {

class BinReader {
public:
    BinReader(const uint8_t* d, size_t n, size_t p = 0) : d_(d), n_(n), p_(p) {}
    void need(size_t k) const { if (p_ + k > n_) throw std::runtime_error("read past end at " + std::to_string(p_)); }
    int32_t i() { need(4); int32_t v; std::memcpy(&v, d_ + p_, 4); p_ += 4; return v; }
    float f() { need(4); float v; std::memcpy(&v, d_ + p_, 4); p_ += 4; return v; }
    uint8_t b() { need(1); return d_[p_++]; }
    void skip(size_t k) { need(k); p_ += k; }
    void skipUpTo(size_t k) { p_ = std::min(p_ + k, n_); }
    uint8_t peek() const { need(1); return d_[p_]; }
    std::string str() {
        int32_t n = i();
        if (n <= 0) return {};
        need(n);
        std::string s(reinterpret_cast<const char*>(d_ + p_), n);
        p_ += n;
        while (!s.empty() && s.back() == '\0') s.pop_back();
        return s;
    }
    bool eof() const { return p_ >= n_; }
    size_t pos() const { return p_; }
private:
    const uint8_t* d_; size_t n_, p_;
};

}  // namespace ra2
