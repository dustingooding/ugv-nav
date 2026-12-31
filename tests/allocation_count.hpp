#pragma once

#include <cstddef>

// The number of heap allocations that this program made: calls of operator new and of the C allocator, from its own code
// and from the libraries that are linked into it. The linker redirects the C calls (see tests/CMakeLists.txt).
auto allocation_count() -> std::size_t;
