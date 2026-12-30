#pragma once

// ============================================================================
// StuCanvas C++26 Native Static Reflection Hasher & Validator (P2996 <meta>)
// ----------------------------------------------------------------------------
// Include ONLY inside the global module fragment (`module;`) of .cpp units,
// never inside .cppm module interfaces.
// Automatically hashes ALL fields (including private members, custom
// constructors, inheritance, STL containers, optional, variant) with zero
// padding-byte contamination and compile-time rejection of raw pointers /
// smart pointers / std::function unless explicitly adapted or skipped.
// ============================================================================

#include <meta>

#ifndef XXH_INLINE_ALL
#define XXH_INLINE_ALL
#endif
#include <xxhash.h>

#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace stucanvas::reflect {

struct Hash128 {
    std::uint64_t lo{0};
    std::uint64_t hi{0};

    [[nodiscard]] bool operator==(const Hash128&) const noexcept = default;

    [[nodiscard]] std::string toHex() const {
        char buf[33]{};
        std::snprintf(buf, sizeof(buf), "%016llx%016llx",
                      static_cast<unsigned long long>(hi),
                      static_cast<unsigned long long>(lo));
        return std::string(buf);
    }
};

// Explicit opt-out wrapper for fields that must not affect cache keys.
template <std::size_t N>
struct FixedName {
    char data[N]{};
    consteval FixedName(const char (&s)[N]) noexcept {
        for (std::size_t i = 0; i < N; ++i) data[i] = s[i];
    }
    [[nodiscard]] consteval std::string_view sv() const noexcept { return {data, N - 1U}; }
};

template <typename T>
struct NoHash {
    T value{};
};

// Specialize SkipHash<T> = std::true_type for types that should always be skipped
// (e.g. PhysicsCachePolicy, runtime scratch caches).
template <typename T>
struct SkipHash : std::false_type {};

template <typename T>
struct SkipHash<NoHash<T>> : std::true_type {};

template <>
struct SkipHash<std::monostate> : std::true_type {};

// Optional customization point for types requiring custom hash semantics
// (e.g. Shadow Length evaluated with ResolvedLengthContext, or handle types).
// Specialize with either:
//   static void hash(ReflectHasher& h, const T& v);
// or (when Ctx != void):
//   static void hash(ReflectHasher& h, const T& v, const Ctx& ctx);
template <typename T, typename Ctx = void>
struct HashAdapter;

namespace detail {

template <typename>
struct AlwaysFalse : std::false_type {};

template <typename> struct IsStdArray : std::false_type {};
template <typename T, std::size_t N> struct IsStdArray<std::array<T, N>> : std::true_type {};

template <typename> struct IsStdVector : std::false_type {};
template <typename T, typename A> struct IsStdVector<std::vector<T, A>> : std::true_type {};

template <typename> struct IsStdDeque : std::false_type {};
template <typename T, typename A> struct IsStdDeque<std::deque<T, A>> : std::true_type {};

template <typename> struct IsStdOptional : std::false_type {};
template <typename T> struct IsStdOptional<std::optional<T>> : std::true_type {};

template <typename> struct IsStdVariant : std::false_type {};
template <typename... Ts> struct IsStdVariant<std::variant<Ts...>> : std::true_type {};

template <typename> struct IsStdPair : std::false_type {};
template <typename A, typename B> struct IsStdPair<std::pair<A, B>> : std::true_type {};

template <typename> struct IsStdTuple : std::false_type {};
template <typename... Ts> struct IsStdTuple<std::tuple<Ts...>> : std::true_type {};

template <typename> struct IsStdSet : std::false_type {};
template <typename K, typename C, typename A> struct IsStdSet<std::set<K, C, A>> : std::true_type {};

template <typename> struct IsStdMap : std::false_type {};
template <typename K, typename V, typename C, typename A> struct IsStdMap<std::map<K, V, C, A>> : std::true_type {};

template <typename> struct IsStdFunction : std::false_type {};
template <typename Sig> struct IsStdFunction<std::function<Sig>> : std::true_type {};

template <typename> struct IsStdSharedPtr : std::false_type {};
template <typename T> struct IsStdSharedPtr<std::shared_ptr<T>> : std::true_type {};

template <typename> struct IsStdUniquePtr : std::false_type {};
template <typename T, typename D> struct IsStdUniquePtr<std::unique_ptr<T, D>> : std::true_type {};

template <typename T, typename Ctx, typename HasherT>
concept HasCtxAdapter = (!std::is_void_v<Ctx>) && requires(HasherT& h, const T& v, const Ctx& c) {
    HashAdapter<T, Ctx>::hash(h, v, c);
};

template <typename T, typename HasherT>
concept HasPlainAdapter = requires(HasherT& h, const T& v) {
    HashAdapter<T, void>::hash(h, v);
};

// Mix the schema once per reflected object, not one string per member at runtime.
// Same-width substitutions, renames and reordering can otherwise produce identical
// value byte streams across builds. Type spellings may change across toolchains,
// which intentionally causes a cold cache.
template<class U, FixedName... Excluded>
consteval std::uint64_t schemaTag() {
    std::uint64_t tag = 14695981039346656037ULL;
    auto mix = [&](std::string_view text) {
        for (char c : text) tag = (tag ^ static_cast<unsigned char>(c)) * 1099511628211ULL;
        tag *= 1099511628211ULL;
    };
    constexpr auto access = std::meta::access_context::unchecked();
    template for (constexpr auto mem : std::define_static_array(std::meta::nonstatic_data_members_of(^^U, access))) {
        using Field = std::remove_cvref_t<typename [:std::meta::type_of(mem):]>;
        if constexpr (!SkipHash<Field>::value && !(std::meta::has_identifier(mem) &&
                      ((std::meta::identifier_of(mem) == Excluded.sv()) || ...))) {
            if constexpr (std::meta::has_identifier(mem)) mix(std::meta::identifier_of(mem));
            mix(std::meta::display_string_of(std::meta::type_of(mem)));
        }
    }
    return tag;
}

} // namespace detail

class ReflectHasher {
public:
    explicit ReflectHasher(std::uint64_t seed = 0x53545543414E5641ULL) noexcept {
        XXH3_128bits_reset_withSeed(&state_, seed);
    }

    void bytes(const void* data, std::size_t n) noexcept {
        if (data != nullptr && n > 0U) {
            XXH3_128bits_update(&state_, data, n);
        }
    }

    template <typename T>
    void scalar(const T& v) noexcept {
        static_assert(std::is_trivially_copyable_v<T>);
        bytes(&v, sizeof(T));
    }

    void addFloat(float v) noexcept {
        std::uint32_t bits = 0;
        if (std::isnan(v)) {
            bits = 0x7fc00000U;
        } else if (v == 0.0f) {
            bits = 0U; // Canonicalize -0.0f -> +0.0f
        } else {
            bits = std::bit_cast<std::uint32_t>(v);
        }
        scalar(bits);
    }

    void addDouble(double v) noexcept {
        std::uint64_t bits = 0;
        if (std::isnan(v)) {
            bits = 0x7ff8000000000000ULL;
        } else if (v == 0.0) {
            bits = 0ULL; // Canonicalize -0.0 -> +0.0
        } else {
            bits = std::bit_cast<std::uint64_t>(v);
        }
        scalar(bits);
    }

    void addDoubleQuantized(double v, double scale = 1000.0) noexcept {
        const std::int64_t q = std::isfinite(v) ? static_cast<std::int64_t>(std::llround(v * scale)) : 0;
        scalar(q);
    }

    void addString(std::string_view s) noexcept {
        const std::uint64_t n = static_cast<std::uint64_t>(s.size());
        scalar(n);
        if (n > 0U) {
            bytes(s.data(), s.size());
        }
    }

    template <typename T, typename Ctx = void>
    void add(const T& v, const Ctx* ctx = nullptr) {
        using U = std::remove_cvref_t<T>;

        if constexpr (SkipHash<U>::value) {
            return;
        } else if constexpr (detail::HasCtxAdapter<U, Ctx, ReflectHasher>) {
            HashAdapter<U, Ctx>::hash(*this, v, *ctx);
        } else if constexpr (detail::HasPlainAdapter<U, ReflectHasher>) {
            HashAdapter<U, void>::hash(*this, v);
        } else if constexpr (std::is_empty_v<U>) {
            // Automatically skips DesignatedInitOnly<T>, std::monostate, empty tag types.
            return;
        } else if constexpr (std::is_same_v<U, bool>) {
            const std::uint8_t b = v ? 1U : 0U;
            scalar(b);
        } else if constexpr (std::is_integral_v<U>) {
            scalar(v);
        } else if constexpr (std::is_same_v<U, float>) {
            addFloat(v);
        } else if constexpr (std::is_same_v<U, double>) {
            addDouble(v);
        } else if constexpr (std::is_enum_v<U>) {
            scalar(static_cast<std::underlying_type_t<U>>(v));
        } else if constexpr (std::is_same_v<U, std::string> || std::is_same_v<U, std::string_view>) {
            addString(v);
        } else if constexpr (detail::IsStdOptional<U>::value) {
            const std::uint8_t present = v.has_value() ? 1U : 0U;
            scalar(present);
            if (v.has_value()) {
                add(*v, ctx);
            }
        } else if constexpr (detail::IsStdVariant<U>::value) {
            const std::uint64_t idx = static_cast<std::uint64_t>(v.index());
            scalar(idx);
            std::visit([&](const auto& alt) { add(alt, ctx); }, v);
        } else if constexpr (std::is_array_v<U>) {
            using Elem = std::remove_extent_t<U>;
            constexpr std::size_t N = std::extent_v<U>;
            if constexpr ((std::is_integral_v<Elem> || std::is_enum_v<Elem>) && !std::is_same_v<Elem, bool>) {
                bytes(v, N * sizeof(Elem));
            } else {
                for (std::size_t i = 0; i < N; ++i) {
                    add(v[i], ctx);
                }
            }
        } else if constexpr (detail::IsStdArray<U>::value) {
            using Elem = typename U::value_type;
            if constexpr ((std::is_integral_v<Elem> || std::is_enum_v<Elem>) && !std::is_same_v<Elem, bool>) {
                bytes(v.data(), v.size() * sizeof(Elem));
            } else {
                for (const auto& elem : v) {
                    add(elem, ctx);
                }
            }
        } else if constexpr (detail::IsStdVector<U>::value) {
            using Elem = typename U::value_type;
            const std::uint64_t n = static_cast<std::uint64_t>(v.size());
            scalar(n);
            if constexpr ((std::is_integral_v<Elem> || std::is_enum_v<Elem>) && !std::is_same_v<Elem, bool>) {
                if (!v.empty()) {
                    bytes(v.data(), v.size() * sizeof(Elem));
                }
            } else {
                for (const auto& elem : v) {
                    add(elem, ctx);
                }
            }
        } else if constexpr (detail::IsStdDeque<U>::value || detail::IsStdSet<U>::value) {
            const std::uint64_t n = static_cast<std::uint64_t>(v.size());
            scalar(n);
            for (const auto& elem : v) {
                add(elem, ctx);
            }
        } else if constexpr (detail::IsStdMap<U>::value) {
            const std::uint64_t n = static_cast<std::uint64_t>(v.size());
            scalar(n);
            for (const auto& [k, val] : v) {
                add(k, ctx);
                add(val, ctx);
            }
        } else if constexpr (detail::IsStdPair<U>::value) {
            add(v.first, ctx);
            add(v.second, ctx);
        } else if constexpr (detail::IsStdTuple<U>::value) {
            std::apply([&](const auto&... elems) { (add(elems, ctx), ...); }, v);
        } else if constexpr (std::is_pointer_v<U> || detail::IsStdFunction<U>::value ||
                             detail::IsStdSharedPtr<U>::value || detail::IsStdUniquePtr<U>::value) {
            static_assert(detail::AlwaysFalse<U>::value,
                          "ReflectHasher: raw pointers, smart pointers, and std::function cannot be hashed "
                          "automatically; specialize stucanvas::reflect::HashAdapter<T> or SkipHash<T>.");
        } else if constexpr (std::is_class_v<U>) {
            scalar(detail::schemaTag<U>());
            constexpr auto access = std::meta::access_context::unchecked();
            template for (constexpr auto base : std::define_static_array(std::meta::bases_of(^^U, access))) {
                add(v.[:base:], ctx);
            }
            template for (constexpr auto mem : std::define_static_array(std::meta::nonstatic_data_members_of(^^U, access))) {
                if constexpr (std::meta::is_bit_field(mem)) {
                    const auto bf = v.[:mem:];
                    add(bf, ctx);
                } else {
                    add(v.[:mem:], ctx);
                }
            }
        } else {
            static_assert(detail::AlwaysFalse<U>::value,
                          "ReflectHasher: unsupported type; specialize HashAdapter<T> or SkipHash<T>.");
        }
    }

    template <FixedName... SkipNames, typename T, typename Ctx = void>
    void addExcluding(const T& v, const Ctx* ctx = nullptr) {
        using U = std::remove_cvref_t<T>;
        static_assert(std::is_class_v<U>, "ReflectHasher::addExcluding requires a class/struct type");
        scalar(detail::schemaTag<U, SkipNames...>());
        constexpr auto access = std::meta::access_context::unchecked();
        static_assert(
            ([&]() consteval {
                for (auto m : std::meta::nonstatic_data_members_of(^^U, access)) {
                    if (std::meta::has_identifier(m) && std::meta::identifier_of(m) == SkipNames.sv()) {
                        return true;
                    }
                }
                return false;
            }() && ...),
            "ReflectHasher::addExcluding: excluded member name does not exist on target type");
        template for (constexpr auto base : std::define_static_array(std::meta::bases_of(^^U, access))) {
            add(v.[:base:], ctx);
        }
        template for (constexpr auto mem : std::define_static_array(std::meta::nonstatic_data_members_of(^^U, access))) {
            constexpr bool skipped =
                (std::meta::has_identifier(mem) &&
                 ((std::meta::identifier_of(mem) == SkipNames.sv()) || ...));
            if constexpr (!skipped) {
                if constexpr (std::meta::is_bit_field(mem)) {
                    const auto bf = v.[:mem:];
                    add(bf, ctx);
                } else {
                    add(v.[:mem:], ctx);
                }
            }
        }
    }

    [[nodiscard]] Hash128 finish128() const noexcept {
        const XXH128_hash_t d = XXH3_128bits_digest(&state_);
        return {.lo = d.low64, .hi = d.high64};
    }

    [[nodiscard]] std::uint64_t finish64() const noexcept {
        const XXH128_hash_t d = XXH3_128bits_digest(&state_);
        return d.low64 ^ (d.high64 * 0x9E3779B97F4A7C15ULL);
    }

private:
    XXH3_state_t state_{};
};

template <typename T>
struct ReflectStdHash {
    [[nodiscard]] std::size_t operator()(const T& v) const noexcept {
        ReflectHasher h;
        h.add(v);
        return static_cast<std::size_t>(h.finish64());
    }
};

// Compile-time reflected field-by-field equality excluding named metadata fields
// (keeps equality strictly in sync with ReflectHasher::addExcluding<SkipNames...>).
template <FixedName... SkipNames, typename T>
[[nodiscard]] bool equalExcluding(const T& a, const T& b) noexcept {
    using U = std::remove_cvref_t<T>;
    static_assert(std::is_class_v<U>, "equalExcluding requires a class/struct type");
    constexpr auto access = std::meta::access_context::unchecked();
    static_assert(
        ([&]() consteval {
            for (auto m : std::meta::nonstatic_data_members_of(^^U, access)) {
                if (std::meta::has_identifier(m) && std::meta::identifier_of(m) == SkipNames.sv()) {
                    return true;
                }
            }
            return false;
        }() && ...),
        "equalExcluding: excluded member name does not exist on target type");
    bool eq = true;
    template for (constexpr auto base : std::define_static_array(std::meta::bases_of(^^U, access))) {
        if (!(a.[:base:] == b.[:base:])) eq = false;
    }
    template for (constexpr auto mem : std::define_static_array(std::meta::nonstatic_data_members_of(^^U, access))) {
        constexpr bool skipped =
            (std::meta::has_identifier(mem) &&
             ((std::meta::identifier_of(mem) == SkipNames.sv()) || ...));
        if constexpr (!skipped) {
            using MemT = std::remove_cvref_t<decltype(a.[:mem:])>;
            if constexpr (std::is_array_v<MemT>) {
                const auto compare = [](this auto self, const auto& x, const auto& y) -> bool {
                    using Value = std::remove_cvref_t<decltype(x)>;
                    if constexpr (std::is_array_v<Value>) {
                        for (std::size_t i = 0; i < std::extent_v<Value>; ++i)
                            if (!self(x[i], y[i])) return false;
                        return true;
                    } else return x == y;
                };
                if (!compare(a.[:mem:], b.[:mem:])) eq = false;
            } else {
                if (!(a.[:mem:] == b.[:mem:])) eq = false;
            }
        }
    }
    return eq;
}

// Automatic recursive finiteness validator via C++26 <meta>.
template <typename T>
[[nodiscard]] bool allFiniteReflect(const T& v) noexcept {
    using U = std::remove_cvref_t<T>;
    if constexpr (SkipHash<U>::value || std::is_empty_v<U>) {
        return true;
    } else if constexpr (std::is_floating_point_v<U>) {
        return std::isfinite(v);
    } else if constexpr (std::is_arithmetic_v<U> || std::is_enum_v<U> ||
                         std::is_same_v<U, std::string> || std::is_same_v<U, std::string_view>) {
        return true;
    } else if constexpr (detail::IsStdOptional<U>::value) {
        return !v.has_value() || allFiniteReflect(*v);
    } else if constexpr (detail::IsStdVariant<U>::value) {
        return std::visit([](const auto& alt) noexcept { return allFiniteReflect(alt); }, v);
    } else if constexpr (std::is_array_v<U>) {
        for (const auto& elem : v) {
            if (!allFiniteReflect(elem)) return false;
        }
        return true;
    } else if constexpr (detail::IsStdArray<U>::value || detail::IsStdVector<U>::value ||
                         detail::IsStdDeque<U>::value || detail::IsStdSet<U>::value) {
        for (const auto& elem : v) {
            if (!allFiniteReflect(elem)) return false;
        }
        return true;
    } else if constexpr (detail::IsStdMap<U>::value) {
        for (const auto& [k, val] : v) {
            if (!allFiniteReflect(k) || !allFiniteReflect(val)) return false;
        }
        return true;
    } else if constexpr (detail::IsStdPair<U>::value) {
        return allFiniteReflect(v.first) && allFiniteReflect(v.second);
    } else if constexpr (detail::IsStdTuple<U>::value) {
        return std::apply([](const auto&... elems) noexcept { return (allFiniteReflect(elems) && ...); }, v);
    } else if constexpr (std::is_class_v<U> && !std::is_pointer_v<U> &&
                         !detail::IsStdFunction<U>::value && !detail::IsStdSharedPtr<U>::value &&
                         !detail::IsStdUniquePtr<U>::value) {
        bool ok = true;
        constexpr auto access = std::meta::access_context::unchecked();
        template for (constexpr auto base : std::define_static_array(std::meta::bases_of(^^U, access))) {
            if (!allFiniteReflect(v.[:base:])) ok = false;
        }
        template for (constexpr auto mem : std::define_static_array(std::meta::nonstatic_data_members_of(^^U, access))) {
            if constexpr (!std::meta::is_bit_field(mem)) {
                if (!allFiniteReflect(v.[:mem:])) ok = false;
            }
        }
        return ok;
    } else {
        return true;
    }
}

} // namespace stucanvas::reflect
