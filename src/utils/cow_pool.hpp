#pragma once

#ifndef XXH_INLINE_ALL
#define XXH_INLINE_ALL
#endif
#include <xxhash.h>

#include <boost/intrusive_ptr.hpp>
#include <boost/unordered/unordered_flat_map.hpp>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <type_traits>
#include <utility>
#include <vector>

namespace StuCanvas::utils {

namespace detail {

template <typename T>
struct CowBox {
    mutable std::atomic<std::uint32_t> refCount{0U};
    std::uint64_t contentHash{0ULL};
    T value;

    template <typename... Args>
    explicit CowBox(std::uint64_t hash, Args&&... args)
        : contentHash(hash), value(std::forward<Args>(args)...) {}
};

template <typename T>
inline void intrusive_ptr_add_ref(const CowBox<T>* p) noexcept {
    p->refCount.fetch_add(1U, std::memory_order_relaxed);
}

template <typename T>
inline void intrusive_ptr_release(const CowBox<T>* p) noexcept {
    if (p->refCount.fetch_sub(1U, std::memory_order_acq_rel) == 1U) {
        delete p;
    }
}

} // namespace detail

/**
 * Atomic intrusive Copy-on-Write handle (boost::intrusive_ptr + single heap allocation).
 * Multiple nodes/assets share the same immutable CowBox<T> until write() is called while shared.
 */
template <typename T>
class CowArc {
public:
    CowArc() = default;

    explicit CowArc(T value, std::uint64_t hash = 0ULL)
        : ptr_(new detail::CowBox<T>(hash, std::move(value))) {}

    [[nodiscard]] bool valid() const noexcept { return ptr_ != nullptr; }
    [[nodiscard]] explicit operator bool() const noexcept { return ptr_ != nullptr; }

    [[nodiscard]] const T& read() const noexcept { return ptr_->value; }
    [[nodiscard]] const T* get() const noexcept { return ptr_ ? &ptr_->value : nullptr; }
    [[nodiscard]] const T* operator->() const noexcept { return &ptr_->value; }
    [[nodiscard]] const T& operator*() const noexcept { return ptr_->value; }

    [[nodiscard]] std::uint64_t contentHash() const noexcept {
        return ptr_ ? ptr_->contentHash : 0ULL;
    }

    [[nodiscard]] std::uint32_t useCount() const noexcept {
        return ptr_ ? ptr_->refCount.load(std::memory_order_acquire) : 0U;
    }

    [[nodiscard]] bool isShared() const noexcept {
        return useCount() > 1U;
    }

    [[nodiscard]] const void* identity() const noexcept {
        return static_cast<const void*>(ptr_.get());
    }

    /**
     * Copy-on-Write mutable access:
     * - If refCount == 1, mutates in place (zero allocation).
     * - If refCount > 1, clones into a fresh CowBox<T> and detaches.
     */
    [[nodiscard]] T& write() {
        if (!ptr_) {
            ptr_.reset(new detail::CowBox<T>(0ULL));
        } else if (ptr_->refCount.load(std::memory_order_acquire) > 1U) {
            if constexpr (std::is_copy_constructible_v<T>) {
                ptr_.reset(new detail::CowBox<T>(0ULL, ptr_->value));
            } else {
                ptr_.reset(new detail::CowBox<T>(0ULL));
            }
        }
        auto* box = const_cast<detail::CowBox<T>*>(ptr_.get());
        box->contentHash = 0ULL;
        return box->value;
    }

    void setContentHash(std::uint64_t hash) noexcept {
        if (ptr_) {
            const_cast<detail::CowBox<T>*>(ptr_.get())->contentHash = hash;
        }
    }

private:
    boost::intrusive_ptr<const detail::CowBox<T>> ptr_{};
};

/**
 * Content-addressed memory merging pool backed by XXH3_64bits + boost::unordered_flat_map.
 * Identical immutable payloads are deduplicated to share a single CowBox<T>.
 */
template <typename T, typename HashFn, typename EqFn>
class ContentMergePool {
public:
    explicit ContentMergePool(HashFn hashFn = HashFn{}, EqFn eqFn = EqFn{})
        : hashFn_(std::move(hashFn)), eqFn_(std::move(eqFn)) {}

    [[nodiscard]] CowArc<T> intern(T value) {
        const std::uint64_t h = hashFn_(value);
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = entries_.find(h);
        if (it != entries_.end()) {
            auto& bucket = it->second;
            for (std::size_t i = 0; i < bucket.size();) {
                if (!bucket[i].valid() || bucket[i].useCount() <= 1U) {
                    bucket[i] = std::move(bucket.back());
                    bucket.pop_back();
                    if (liveCount_ > 0U) --liveCount_;
                    continue;
                }
                if (eqFn_(bucket[i].read(), value)) {
                    ++mergedHits_;
                    return bucket[i];
                }
                ++i;
            }
            if (bucket.empty()) {
                entries_.erase(it);
            }
        }
        if (entries_.size() >= nextPruneThreshold_) {
            pruneDeadLocked();
        }
        CowArc<T> handle(std::move(value), h);
        entries_[h].push_back(handle);
        ++liveCount_;
        return handle;
    }

    std::size_t pruneDead() {
        std::lock_guard<std::mutex> lock(mutex_);
        return pruneDeadLocked();
    }

    [[nodiscard]] std::size_t uniqueCount() const noexcept {
        std::lock_guard<std::mutex> lock(mutex_);
        return liveCount_;
    }

    [[nodiscard]] std::size_t mergedHits() const noexcept {
        std::lock_guard<std::mutex> lock(mutex_);
        return mergedHits_;
    }

    void clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        entries_.clear();
        liveCount_ = 0U;
        mergedHits_ = 0U;
        nextPruneThreshold_ = 256U;
    }

private:
    std::size_t pruneDeadLocked() {
        std::size_t removed = 0U;
        for (auto it = entries_.begin(); it != entries_.end();) {
            auto& bucket = it->second;
            for (std::size_t i = 0; i < bucket.size();) {
                if (!bucket[i].valid() || bucket[i].useCount() <= 1U) {
                    bucket[i] = std::move(bucket.back());
                    bucket.pop_back();
                    if (liveCount_ > 0U) --liveCount_;
                    ++removed;
                    continue;
                }
                ++i;
            }
            if (bucket.empty()) {
                it = entries_.erase(it);
            } else {
                ++it;
            }
        }
        nextPruneThreshold_ = std::max<std::size_t>(256U, liveCount_ * 2U);
        return removed;
    }

    HashFn hashFn_;
    EqFn eqFn_;
    mutable std::mutex mutex_;
    boost::unordered_flat_map<std::uint64_t, std::vector<CowArc<T>>> entries_;
    std::size_t liveCount_{0U};
    std::size_t mergedHits_{0U};
    std::size_t nextPruneThreshold_{256U};
};

[[nodiscard]] inline std::uint64_t xxh3HashBytes(const void* data, std::size_t bytes, std::uint64_t seed = 0ULL) noexcept {
    return static_cast<std::uint64_t>(XXH3_64bits_withSeed(data, bytes, seed));
}

template <typename Pod>
[[nodiscard]] inline std::uint64_t xxh3HashPod(const Pod& value, std::uint64_t seed = 0ULL) noexcept {
    return static_cast<std::uint64_t>(XXH3_64bits_withSeed(&value, sizeof(Pod), seed));
}

} // namespace StuCanvas::utils
