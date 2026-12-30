#pragma once

#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <cstddef>
#include <utility>
#include <vector>

namespace sc_cgal_detail {
using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
using Sample = std::pair<Kernel::Point_3, Kernel::Vector_3>;

// The indices refer to the original order, even after MST orientation.
std::vector<std::vector<std::size_t>> orientComponents(std::vector<Sample>& samples,
                                                        unsigned neighbors);
}
