// AtomicSharedPtr: the std::atomic<std::shared_ptr> form (where the standard
// library has it) and the free-function fallback (libc++, Android) behave the
// same. The fallback is tested on every platform.

#include <gtest/gtest.h>

#include <atomic>
#include <memory>
#include <thread>
#include <vector>

#include "atomic_shared_ptr.h"

namespace voyahslam::remote::detail {
namespace {

template <typename TAtomic>
class AtomicSharedPtrTest : public ::testing::Test {};

#if defined(__cpp_lib_atomic_shared_ptr) && __cpp_lib_atomic_shared_ptr >= 201711L
using Forms = ::testing::Types<AtomicSharedPtr<const int, false>, AtomicSharedPtr<const int, true>>;
#else
using Forms = ::testing::Types<AtomicSharedPtr<const int, false>>;
#endif
TYPED_TEST_SUITE(AtomicSharedPtrTest, Forms);

TYPED_TEST(AtomicSharedPtrTest, StartsEmpty) {
    const TypeParam value;
    EXPECT_EQ(value.load(), nullptr);
}

TYPED_TEST(AtomicSharedPtrTest, StoreLoadExchange) {
    TypeParam value;
    const auto one = std::make_shared<const int>(1);
    value.store(one, std::memory_order_release);
    EXPECT_EQ(value.load(std::memory_order_acquire), one);
    EXPECT_EQ(one.use_count(), 2);

    const auto two = std::make_shared<const int>(2);
    EXPECT_EQ(value.exchange(two, std::memory_order_acq_rel), one);
    EXPECT_EQ(one.use_count(), 1);  // released by the exchange
    EXPECT_EQ(value.exchange(nullptr), two);
    EXPECT_EQ(value.load(), nullptr);
}

TYPED_TEST(AtomicSharedPtrTest, CompareExchange) {
    TypeParam value;
    const auto one = std::make_shared<const int>(1);
    std::shared_ptr<const int> expected;
    EXPECT_TRUE(value.compare_exchange_strong(expected, one, std::memory_order_acq_rel));
    EXPECT_EQ(value.load(), one);

    // Fails against another pointer to an equal value, and reports the current one.
    expected = std::make_shared<const int>(1);
    EXPECT_FALSE(value.compare_exchange_strong(expected, nullptr, std::memory_order_acq_rel));
    EXPECT_EQ(expected, one);
    EXPECT_EQ(value.load(), one);
}

// Each thread claims slots by compare-exchange (PeerBoard's pattern): every
// slot ends with exactly one claimant and no pointer is lost or doubly freed.
TYPED_TEST(AtomicSharedPtrTest, ConcurrentClaimsTakeEachSlotOnce) {
    constexpr int kSlots = 64;
    constexpr int kThreads = 8;
    std::vector<TypeParam> slots(kSlots);
    std::atomic<int> claimed{0};
    std::vector<std::thread> threads;
    for (int t = 0; t < kThreads; ++t) {
        threads.emplace_back([&, t] {
            for (int s = 0; s < kSlots; ++s) {
                std::shared_ptr<const int> expected;
                if (slots[s].compare_exchange_strong(expected, std::make_shared<const int>(t),
                                                     std::memory_order_acq_rel)) {
                    claimed.fetch_add(1);
                }
            }
        });
    }
    for (std::thread& thread : threads) thread.join();
    EXPECT_EQ(claimed.load(), kSlots);
    for (const TypeParam& slot : slots) {
        const auto owner = slot.load();
        ASSERT_NE(owner, nullptr);
        EXPECT_EQ(owner.use_count(), 2);  // the slot and `owner`
    }
}

// One writer replaces the pointer while readers load it: a reader always sees a
// whole, live object (the handler/observer hand-off of a snapshot).
TYPED_TEST(AtomicSharedPtrTest, ReadersSeeWholeObjectsWhileAWriterReplaces) {
    TypeParam value;
    value.store(std::make_shared<const int>(0));
    std::atomic<bool> done{false};
    std::vector<std::thread> readers;
    std::atomic<int> bad{0};
    for (int r = 0; r < 4; ++r) {
        readers.emplace_back([&] {
            while (!done.load(std::memory_order_acquire)) {
                const auto seen = value.load(std::memory_order_acquire);
                if (!seen || *seen < 0) bad.fetch_add(1);
            }
        });
    }
    for (int i = 1; i <= 20000; ++i) {
        value.store(std::make_shared<const int>(i), std::memory_order_release);
    }
    done.store(true, std::memory_order_release);
    for (std::thread& reader : readers) reader.join();
    EXPECT_EQ(bad.load(), 0);
    EXPECT_EQ(*value.load(), 20000);
}

}  // namespace
}  // namespace voyahslam::remote::detail
