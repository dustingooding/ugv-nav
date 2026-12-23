#include <catch2/catch_test_macros.hpp>

#include <vector>

#include "estimation/ring_buffer.hpp"

namespace {

auto items_of(const estimation::RingBuffer<int>& buffer) -> std::vector<int>
{
  std::vector<int> items;
  for (std::size_t index = 0; index < buffer.size(); ++index) { items.push_back(buffer[index]); }
  return items;
}

// A buffer for four items that holds 3, 4 and 5 across the end of its memory.
auto wrapped() -> estimation::RingBuffer<int>
{
  estimation::RingBuffer<int> buffer{ 4, 0 };
  for (const int item : { 1, 2, 3 }) { buffer.insert(buffer.size(), item); }
  buffer.pop_front();
  buffer.pop_front();
  for (const int item : { 4, 5 }) { buffer.insert(buffer.size(), item); }
  return buffer;
}

}// namespace

TEST_CASE("Ring buffer: it keeps the order of its items across the end of its memory", "[ring_buffer]")
{
  CHECK(items_of(wrapped()) == std::vector{ 3, 4, 5 });
}

TEST_CASE("Ring buffer: an item goes in before another", "[ring_buffer]")
{
  auto buffer = wrapped();

  buffer.insert(1, 9);

  CHECK(items_of(buffer) == std::vector{ 3, 9, 4, 5 });
  CHECK(buffer.full());
}
