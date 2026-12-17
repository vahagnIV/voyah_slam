#ifndef VOYAHSLAM_REMOTE_ATOMIC_SHARED_PTR_H
#define VOYAHSLAM_REMOTE_ATOMIC_SHARED_PTR_H

// Private to voyah_grpc: an atomic std::shared_ptr that also builds where the
// standard library lacks std::atomic<std::shared_ptr<T>> (C++20, P0718).
// libstdc++ has it; libc++, the Android NDK's library (r30, clang 21), does
// not, so there the same operations go through the shared_ptr overloads of
// the std::atomic_* free functions (C++11, deprecated in C++20 but present in
// both libraries). Both forms are atomic with respect to each other's
// operations on the same object; both are implemented by the library with an
// internal lock (libstdc++: a spin bit in the pointer; libc++: a small global
// mutex pool), so neither is lock-free in the hardware sense, as before.

#include <atomic>
#include <memory>
#include <utility>
#include <version>

namespace voyahslam::remote::detail {

#if defined(__cpp_lib_atomic_shared_ptr) && __cpp_lib_atomic_shared_ptr >= 201711L
inline constexpr bool kHasAtomicSharedPtr = true;
#else
inline constexpr bool kHasAtomicSharedPtr = false;
#endif

// The operations voyah_grpc uses: load, store, exchange,
// compare_exchange_strong, with the memory orders of std::atomic. kNative
// selects std::atomic<std::shared_ptr<T>>; false, the free functions (the
// fallback is instantiated on every platform by the unit tests).
template <typename T, bool kNative = kHasAtomicSharedPtr>
class AtomicSharedPtr;

#if defined(__cpp_lib_atomic_shared_ptr) && __cpp_lib_atomic_shared_ptr >= 201711L
template <typename T>
class AtomicSharedPtr<T, true> {
public:
    using Ptr = std::shared_ptr<T>;

    AtomicSharedPtr() = default;
    AtomicSharedPtr(const AtomicSharedPtr&) = delete;
    AtomicSharedPtr& operator=(const AtomicSharedPtr&) = delete;

    [[nodiscard]] Ptr load(std::memory_order order = std::memory_order_seq_cst) const {
        return value_.load(order);
    }
    void store(Ptr desired, std::memory_order order = std::memory_order_seq_cst) {
        value_.store(std::move(desired), order);
    }
    Ptr exchange(Ptr desired, std::memory_order order = std::memory_order_seq_cst) {
        return value_.exchange(std::move(desired), order);
    }
    bool compare_exchange_strong(Ptr& expected, Ptr desired,
                                 std::memory_order order = std::memory_order_seq_cst) {
        return value_.compare_exchange_strong(expected, std::move(desired), order);
    }

private:
    std::atomic<Ptr> value_;
};
#endif

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#endif
template <typename T>
class AtomicSharedPtr<T, false> {
public:
    using Ptr = std::shared_ptr<T>;

    AtomicSharedPtr() = default;
    AtomicSharedPtr(const AtomicSharedPtr&) = delete;
    AtomicSharedPtr& operator=(const AtomicSharedPtr&) = delete;

    [[nodiscard]] Ptr load(std::memory_order order = std::memory_order_seq_cst) const {
        return std::atomic_load_explicit(&value_, order);
    }
    void store(Ptr desired, std::memory_order order = std::memory_order_seq_cst) {
        std::atomic_store_explicit(&value_, std::move(desired), order);
    }
    Ptr exchange(Ptr desired, std::memory_order order = std::memory_order_seq_cst) {
        return std::atomic_exchange_explicit(&value_, std::move(desired), order);
    }
    bool compare_exchange_strong(Ptr& expected, Ptr desired,
                                 std::memory_order order = std::memory_order_seq_cst) {
        return std::atomic_compare_exchange_strong_explicit(&value_, &expected, std::move(desired), order,
                                                            FailureOrder(order));
    }

private:
    // The failure order of a compare-exchange may not be a release order
    // (std::atomic derives it the same way from a single order).
    static constexpr std::memory_order FailureOrder(std::memory_order order) {
        switch (order) {
            case std::memory_order_acq_rel: return std::memory_order_acquire;
            case std::memory_order_release: return std::memory_order_relaxed;
            default: return order;
        }
    }

    // Accessed only through the std::atomic_* free functions.
    Ptr value_;
};
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

}  // namespace voyahslam::remote::detail

#endif  // VOYAHSLAM_REMOTE_ATOMIC_SHARED_PTR_H
