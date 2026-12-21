#pragma once

#include <string>
#include <vector>

#include "costmap/zones.hpp"

namespace app {

// The zones that the operator declares for a site, from one file.
struct ZoneSet
{
  std::string name;
  std::string description;
  std::vector<costmap::Zone> zones;
};

}// namespace app
