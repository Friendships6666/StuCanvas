#pragma once

namespace stucanvas::detail {

// Use as the first aggregate member. Only the owning type may initialize
// it, so positional initialization cannot skip it or supply an empty brace.
template <class Owner>
class DesignatedInitOnly {
    friend Owner;

    constexpr DesignatedInitOnly() noexcept = default;
    constexpr DesignatedInitOnly(const DesignatedInitOnly&) noexcept = default;
    constexpr DesignatedInitOnly& operator=(const DesignatedInitOnly&) noexcept = default;

public:
    constexpr bool operator==(const DesignatedInitOnly&) const noexcept = default;
};

} // namespace stucanvas::detail
