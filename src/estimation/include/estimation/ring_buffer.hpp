#pragma once

#include <cstddef>
#include <utility>
#include <vector>

namespace estimation {

// A queue with room for a fixed number of items. It allocates its memory once, at construction.
template<typename T> class RingBuffer
{
public:
  // `blank` fills the places that hold no item.
  RingBuffer(std::size_t capacity, const T& blank) : places_(capacity, blank) {}

  [[nodiscard]] auto size() const -> std::size_t { return size_; }
  [[nodiscard]] auto empty() const -> bool { return size_ == 0; }
  [[nodiscard]] auto full() const -> bool { return size_ == places_.size(); }

  // The item at `index`, from the oldest.
  [[nodiscard]] auto operator[](std::size_t index) -> T& { return places_[place(index)]; }
  [[nodiscard]] auto operator[](std::size_t index) const -> const T& { return places_[place(index)]; }

  void pop_front()
  {
    first_ = place(1);
    --size_;
  }

  // Puts `item` before the item at `index`, and at the end when `index` is the size. The buffer must not be full.
  void insert(std::size_t index, const T& item)
  {
    ++size_;
    for (std::size_t later = size_ - 1; later > index; --later) { (*this)[later] = std::move((*this)[later - 1]); }
    (*this)[index] = item;
  }

private:
  [[nodiscard]] auto place(std::size_t index) const -> std::size_t { return (first_ + index) % places_.size(); }

  std::vector<T> places_;
  std::size_t first_{};
  std::size_t size_{};
};

}// namespace estimation
