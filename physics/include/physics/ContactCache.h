#ifndef CONTACT_CACHE_H
#define CONTACT_CACHE_H

#include <cstdint>
#include <unordered_map>

// Persists accumulated impulses across simulation frames (warm starting).
// Contacts are keyed by the two body indices and a stable feature index;
// floor contacts use FLOOR_BODY as the second index.
class ContactCache {
public:
    static constexpr int FLOOR_BODY = -1;

    struct Impulses {
        float normal = 0.0f;
        float tangent = 0.0f;
    };

    static uint64_t makeKey(int a, int b, int feature) {
        return (uint64_t(static_cast<uint32_t>(a)) << 32)
             | (uint64_t(static_cast<uint16_t>(b)) << 16)
             | uint64_t(static_cast<uint16_t>(feature));
    }

    void beginFrame() {
        previous_ = current_;
        current_.clear();
    }

    Impulses previous(int a, int b, int feature) const {
        auto it = previous_.find(makeKey(a, b, feature));
        return it == previous_.end() ? Impulses{} : it->second;
    }

    void store(int a, int b, int feature, float normal, float tangent) {
        current_[makeKey(a, b, feature)] = Impulses{normal, tangent};
    }

    void clear() {
        previous_.clear();
        current_.clear();
    }

private:
    std::unordered_map<uint64_t, Impulses> previous_;
    std::unordered_map<uint64_t, Impulses> current_;
};

#endif
