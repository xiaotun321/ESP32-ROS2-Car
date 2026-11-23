#pragma once
#include <vector>
#include <cstring>
namespace storage {
extern std::vector<unsigned char> bytes;
extern bool failWrite;
}
class Preferences {
public:
    bool begin(const char *, bool = false) { return true; }
    void end() {}
    size_t getBytesLength(const char *) { return storage::bytes.size(); }
    size_t getBytes(const char *, void *p, size_t size) {
        if (size < storage::bytes.size()) return 0;
        if (!storage::bytes.empty()) std::memcpy(p, storage::bytes.data(), storage::bytes.size());
        return storage::bytes.size();
    }
    size_t putBytes(const char *, const void *p, size_t size) {
        if (storage::failWrite) return 0;
        const auto *b = static_cast<const unsigned char *>(p);
        storage::bytes.assign(b, b + size);
        return size;
    }
};
