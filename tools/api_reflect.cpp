// StuCanvas C++26 Compile-Time Reflection API Exporter
// Zero manual registration: imports `stucanvas` and recursively reflects `^^stucanvas`
// via <meta> (P2996) into compact static arrays, then formats JSON at runtime in <5ms.

#include <cstdint>
#include <fstream>
#include <iostream>
#include <meta>
#include <source_location>
#include <span>
#include <string>
#include <string_view>
#include <vector>

import stucanvas;

namespace {

namespace meta = std::meta;

struct StrSpan {
    std::uint32_t off{0};
    std::uint32_t len{0};
};

struct RawSource {
    StrSpan file{};
    std::uint32_t line{0};
};

struct RawField {
    std::uint32_t typeIdx{0};
    StrSpan name{};
    StrSpan type{};
    RawSource source{};
};

struct RawType {
    StrSpan nsQual{};
    StrSpan qualPrefix{};
    StrSpan name{};
    RawSource source{};
};

struct RawEnumValue {
    std::uint32_t enumIdx{0};
    StrSpan name{};
};

struct RawEnum {
    StrSpan nsQual{};
    StrSpan qualPrefix{};
    StrSpan name{};
    StrSpan underlyingType{};
    RawSource source{};
};

struct RawAlias {
    StrSpan nsQual{};
    StrSpan qualPrefix{};
    StrSpan name{};
    StrSpan targetType{};
    RawSource source{};
};

struct RawParam {
    std::uint32_t funcIdx{0};
    StrSpan name{};
    StrSpan type{};
    bool hasDefault{false};
};

struct RawFunc {
    StrSpan nsQual{};
    StrSpan ownerName{};
    StrSpan ownerQual{};
    StrSpan name{};
    StrSpan returnType{};
    StrSpan receiverType{};
    StrSpan receiverRawType{};
    StrSpan receiverName{};
    StrSpan receiverPassing{};
    bool isStatic{false};
    bool isConst{false};
    bool hasExplicitObj{false};
    bool chainable{false};
    RawSource source{};
};

struct RawBase {
    std::uint32_t typeIdx{0};
    StrSpan baseType{};
};

struct RawVariable {
    StrSpan nsQual{};
    StrSpan ownerName{};
    StrSpan ownerQual{};
    StrSpan name{};
    StrSpan type{};
    RawSource source{};
};

struct RawTemplate {
    StrSpan nsQual{};
    StrSpan ownerName{};
    StrSpan ownerQual{};
    StrSpan name{};
    StrSpan kind{};
    RawSource source{};
};

struct CollectedApi {
    std::string pool;
    std::vector<RawType> types;
    std::vector<RawField> fields;
    std::vector<RawBase> bases;
    std::vector<RawEnum> enums;
    std::vector<RawEnumValue> enumValues;
    std::vector<RawAlias> aliases;
    std::vector<RawFunc> funcs;
    std::vector<RawParam> params;
    std::vector<RawTemplate> templates;
    std::vector<RawVariable> variables;

    consteval StrSpan intern(std::string_view sv) {
        if (sv.empty()) return {0U, 0U};
        const std::uint32_t off = static_cast<std::uint32_t>(pool.size());
        pool.append(sv);
        return {off, static_cast<std::uint32_t>(sv.size())};
    }

    consteval RawSource sourceOf(meta::info item) {
        const std::source_location loc = meta::source_location_of(item);
        return {
            intern(loc.file_name() ? std::string_view(loc.file_name()) : std::string_view{}),
            static_cast<std::uint32_t>(loc.line()),
        };
    }
};

consteval bool isSkippableMemberFunc(meta::info fn) {
    if (!meta::is_function(fn) || !meta::is_public(fn)) return true;
    if (meta::is_constructor(fn) || meta::is_destructor(fn)) return true;
    if (meta::is_copy_assignment(fn) || meta::is_move_assignment(fn)) return true;
    if (meta::is_deleted(fn)) return true;
    if (meta::is_conversion_function(fn)) return true;
    return false;
}

consteval std::string_view funcNameOf(meta::info fn) {
    return meta::has_identifier(fn) ? meta::identifier_of(fn) : meta::display_string_of(fn);
}

consteval void collectFunc(CollectedApi& api,
                           StrSpan nsQual,
                           StrSpan ownerName,
                           StrSpan ownerQual,
                           meta::info ownerType,
                           meta::info fn) {
    const auto allParams = meta::parameters_of(fn);
    const bool hasExplicitObj = !allParams.empty() && meta::is_explicit_object_parameter(allParams.front());
    const bool isStatic = (ownerQual.len > 0U) && meta::is_static_member(fn);
    const bool isConstFn = (ownerQual.len > 0U) && !isStatic && !hasExplicitObj && meta::is_const(fn);
    const meta::info retType = meta::return_type_of(fn);

    RawFunc rf{};
    rf.nsQual = nsQual;
    rf.ownerName = ownerName;
    rf.ownerQual = ownerQual;
    rf.name = api.intern(funcNameOf(fn));
    rf.returnType = api.intern(meta::display_string_of(retType));
    rf.isStatic = isStatic;
    rf.isConst = isConstFn;
    rf.hasExplicitObj = hasExplicitObj;
    rf.source = api.sourceOf(fn);

    if (hasExplicitObj) {
        const meta::info recvT = meta::type_of(allParams.front());
        rf.receiverRawType = api.intern(meta::display_string_of(recvT));
        rf.receiverType = api.intern(meta::display_string_of(meta::remove_cvref(recvT)));
        rf.receiverName = meta::has_identifier(allParams.front()) ? api.intern(meta::identifier_of(allParams.front())) : StrSpan{};
        if (meta::is_rvalue_reference_type(recvT)) {
            rf.receiverPassing = api.intern("rvalue_ref");
        } else if (meta::is_lvalue_reference_type(recvT)) {
            rf.receiverPassing = api.intern(meta::is_const(meta::remove_reference(recvT)) ? "const_ref" : "lvalue_ref");
        } else {
            rf.receiverPassing = api.intern("value");
        }
        if (ownerType != meta::info{} && meta::remove_cvref(retType) == meta::dealias(ownerType)) {
            rf.chainable = true;
        }
    }

    const std::uint32_t funcIdx = static_cast<std::uint32_t>(api.funcs.size());
    api.funcs.push_back(rf);

    const std::size_t startIdx = hasExplicitObj ? 1U : 0U;
    for (std::size_t i = startIdx; i < allParams.size(); ++i) {
        const meta::info p = allParams[i];
        api.params.push_back(RawParam{
            .funcIdx = funcIdx,
            .name = meta::has_identifier(p) ? api.intern(meta::identifier_of(p)) : StrSpan{},
            .type = api.intern(meta::display_string_of(meta::type_of(p))),
            .hasDefault = meta::has_default_argument(p),
        });
    }
}

consteval void collectEnum(CollectedApi& api,
                           meta::info en,
                           StrSpan nsQual,
                           StrSpan qualPrefix) {
    if (!meta::has_identifier(en) || !meta::is_complete_type(en)) return;
    const std::uint32_t enumIdx = static_cast<std::uint32_t>(api.enums.size());
    api.enums.push_back(RawEnum{
        .nsQual = nsQual,
        .qualPrefix = qualPrefix,
        .name = api.intern(meta::identifier_of(en)),
        .underlyingType = api.intern(meta::display_string_of(meta::underlying_type(en))),
        .source = api.sourceOf(en),
    });
    for (const meta::info e : meta::enumerators_of(en)) {
        if (!meta::has_identifier(e)) continue;
        api.enumValues.push_back(RawEnumValue{.enumIdx = enumIdx, .name = api.intern(meta::identifier_of(e))});
    }
}

consteval void collectAlias(CollectedApi& api,
                            meta::info aliasInfo,
                            StrSpan nsQual,
                            StrSpan qualPrefix) {
    if (!meta::has_identifier(aliasInfo)) return;
    api.aliases.push_back(RawAlias{
        .nsQual = nsQual,
        .qualPrefix = qualPrefix,
        .name = api.intern(meta::identifier_of(aliasInfo)),
        .targetType = api.intern(meta::display_string_of(meta::dealias(aliasInfo))),
        .source = api.sourceOf(aliasInfo),
    });
}

consteval void collectClass(CollectedApi& api,
                            meta::info cls,
                            StrSpan nsQual,
                            StrSpan qualPrefix) {
    if (!meta::has_identifier(cls) || !meta::is_complete_type(cls)) return;
    const std::string_view nameSv = meta::identifier_of(cls);
    const StrSpan name = api.intern(nameSv);
    const std::string_view prefixSv(api.pool.data() + qualPrefix.off, qualPrefix.len);
    const StrSpan clsQual = api.intern(std::string(prefixSv) + "::" + std::string(nameSv));

    const std::uint32_t typeIdx = static_cast<std::uint32_t>(api.types.size());
    api.types.push_back(RawType{
        .nsQual = nsQual,
        .qualPrefix = qualPrefix,
        .name = name,
        .source = api.sourceOf(cls),
    });

    for (const meta::info b : meta::bases_of(cls, meta::access_context::current())) {
        api.bases.push_back(RawBase{
            .typeIdx = typeIdx,
            .baseType = api.intern(meta::display_string_of(meta::type_of(b))),
        });
    }

    for (const meta::info m : meta::nonstatic_data_members_of(cls, meta::access_context::current())) {
        if (!meta::is_public(m) || !meta::has_identifier(m)) continue;
        const std::string_view fname = meta::identifier_of(m);
        if (fname == "designatedInitOnly") continue;
        api.fields.push_back(RawField{
            .typeIdx = typeIdx,
            .name = api.intern(fname),
            .type = api.intern(meta::display_string_of(meta::type_of(m))),
            .source = api.sourceOf(m),
        });
    }

    for (const meta::info sm : meta::static_data_members_of(cls, meta::access_context::current())) {
        if (!meta::is_public(sm) || !meta::has_identifier(sm)) continue;
        api.variables.push_back(RawVariable{
            .nsQual = nsQual,
            .ownerName = name,
            .ownerQual = clsQual,
            .name = api.intern(meta::identifier_of(sm)),
            .type = api.intern(meta::display_string_of(meta::type_of(sm))),
            .source = api.sourceOf(sm),
        });
    }

    for (const meta::info mem : meta::members_of(cls, meta::access_context::current())) {
        if (meta::is_function(mem)) {
            if (isSkippableMemberFunc(mem)) continue;
            collectFunc(api, nsQual, name, clsQual, cls, mem);
        } else if (meta::is_function_template(mem) && meta::is_public(mem) && meta::has_identifier(mem)) {
            api.templates.push_back(RawTemplate{
                .nsQual = nsQual,
                .ownerName = name,
                .ownerQual = clsQual,
                .name = api.intern(meta::identifier_of(mem)),
                .kind = api.intern("method_template"),
                .source = api.sourceOf(mem),
            });
        } else if (meta::is_class_template(mem) && meta::is_public(mem) && meta::has_identifier(mem)) {
            api.templates.push_back(RawTemplate{
                .nsQual = nsQual,
                .ownerName = name,
                .ownerQual = clsQual,
                .name = api.intern(meta::identifier_of(mem)),
                .kind = api.intern("class_template"),
                .source = api.sourceOf(mem),
            });
        } else if (meta::is_type(mem) && meta::is_public(mem)) {
            if (mem != meta::dealias(mem)) {
                collectAlias(api, mem, nsQual, clsQual);
            } else if (meta::is_enum_type(mem)) {
                collectEnum(api, mem, nsQual, clsQual);
            } else if (meta::is_class_type(mem)) {
                collectClass(api, mem, nsQual, clsQual);
            }
        }
    }
}

consteval void collectNamespace(CollectedApi& api, meta::info ns, StrSpan nsQual) {
    for (const meta::info item : meta::members_of(ns, meta::access_context::current())) {
        if (meta::is_namespace(item) && meta::has_identifier(item)) {
            const std::string_view subName = meta::identifier_of(item);
            if (subName == "detail") continue;
            const std::string_view nsSv(api.pool.data() + nsQual.off, nsQual.len);
            const StrSpan subQual = api.intern(std::string(nsSv) + "::" + std::string(subName));
            collectNamespace(api, item, subQual);
        } else if (meta::is_type(item)) {
            if (item != meta::dealias(item)) {
                collectAlias(api, item, nsQual, nsQual);
            } else if (meta::is_enum_type(item)) {
                collectEnum(api, item, nsQual, nsQual);
            } else if (meta::is_class_type(item)) {
                collectClass(api, item, nsQual, nsQual);
            }
        } else if (meta::is_function(item) && !meta::is_deleted(item) && meta::has_identifier(item)) {
            collectFunc(api, nsQual, StrSpan{}, StrSpan{}, meta::info{}, item);
        } else if (meta::is_class_template(item) && meta::has_identifier(item)) {
            api.templates.push_back(RawTemplate{
                .nsQual = nsQual,
                .ownerName = StrSpan{},
                .ownerQual = StrSpan{},
                .name = api.intern(meta::identifier_of(item)),
                .kind = api.intern("class_template"),
                .source = api.sourceOf(item),
            });
        } else if (meta::is_function_template(item) && meta::has_identifier(item)) {
            api.templates.push_back(RawTemplate{
                .nsQual = nsQual,
                .ownerName = StrSpan{},
                .ownerQual = StrSpan{},
                .name = api.intern(meta::identifier_of(item)),
                .kind = api.intern("function_template"),
                .source = api.sourceOf(item),
            });
        } else if (meta::is_alias_template(item) && meta::has_identifier(item)) {
            api.templates.push_back(RawTemplate{
                .nsQual = nsQual,
                .ownerName = StrSpan{},
                .ownerQual = StrSpan{},
                .name = api.intern(meta::identifier_of(item)),
                .kind = api.intern("alias_template"),
                .source = api.sourceOf(item),
            });
        } else if (meta::is_variable(item) && meta::has_identifier(item)) {
            api.variables.push_back(RawVariable{
                .nsQual = nsQual,
                .ownerName = StrSpan{},
                .ownerQual = StrSpan{},
                .name = api.intern(meta::identifier_of(item)),
                .type = api.intern(meta::display_string_of(meta::type_of(item))),
                .source = api.sourceOf(item),
            });
        }
    }
}

consteval CollectedApi collectAll() {
    CollectedApi api;
    api.pool.reserve(512U * 1024U);
    const StrSpan rootNs = api.intern("stucanvas");
    collectNamespace(api, ^^stucanvas, rootNs);
    return api;
}

struct StaticApiTable {
    const char* pool;
    std::span<const RawType> types;
    std::span<const RawField> fields;
    std::span<const RawBase> bases;
    std::span<const RawEnum> enums;
    std::span<const RawEnumValue> enumValues;
    std::span<const RawAlias> aliases;
    std::span<const RawFunc> funcs;
    std::span<const RawParam> params;
    std::span<const RawTemplate> templates;
    std::span<const RawVariable> variables;

    constexpr std::string_view str(StrSpan s) const noexcept {
        return s.len ? std::string_view(pool + s.off, s.len) : std::string_view{};
    }
};

consteval StaticApiTable buildStaticTable() {
    const CollectedApi api = collectAll();
    return StaticApiTable{
        .pool = std::define_static_string(api.pool),
        .types = std::define_static_array(api.types),
        .fields = std::define_static_array(api.fields),
        .bases = std::define_static_array(api.bases),
        .enums = std::define_static_array(api.enums),
        .enumValues = std::define_static_array(api.enumValues),
        .aliases = std::define_static_array(api.aliases),
        .funcs = std::define_static_array(api.funcs),
        .params = std::define_static_array(api.params),
        .templates = std::define_static_array(api.templates),
        .variables = std::define_static_array(api.variables),
    };
}

constexpr StaticApiTable kApi = buildStaticTable();

// Runtime JSON formatting (fast, <5ms)
std::string cleanDisplayType(std::string_view raw) {
    // 1. Strip GCC module attachment suffixes (`@stucanvas.modeling`) and `{aka ...}` annotations
    std::string out;
    out.reserve(raw.size());
    for (std::size_t i = 0; i < raw.size();) {
        if (raw[i] == '@') {
            ++i;
            while (i < raw.size()) {
                const char c = raw[i];
                const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                                (c >= '0' && c <= '9') || c == '_' || c == '.' || c == ':';
                if (!ok) break;
                ++i;
            }
        } else if (raw.substr(i).starts_with(" {aka ")) {
            int depth = 0;
            ++i; // advance to '{'
            while (i < raw.size()) {
                if (raw[i] == '{') ++depth;
                else if (raw[i] == '}') {
                    --depth;
                    if (depth == 0) {
                        ++i;
                        break;
                    }
                }
                ++i;
            }
        } else {
            out.push_back(raw[i++]);
        }
    }
    // 2. Normalize verbose libstdc++ ABI string spellings to idiomatic C++26 types
    auto replaceAll = [&](std::string_view from, std::string_view to) {
        std::size_t pos = 0;
        while ((pos = out.find(from, pos)) != std::string::npos) {
            out.replace(pos, from.size(), to);
            pos += to.size();
        }
    };
    replaceAll("std::__cxx11::basic_string<char>", "std::string");
    replaceAll("std::basic_string_view<char>", "std::string_view");
    return out;
}

std::string_view normalizeSourceFile(std::string_view path) {
    if (path.starts_with("./")) path.remove_prefix(2U);
    const std::size_t pos = path.find("src/");
    return (pos != std::string_view::npos) ? path.substr(pos) : path;
}

void writeJsonStr(std::ostream& os, std::string_view sv) {
    os.put('"');
    for (const char ch : sv) {
        switch (ch) {
            case '"': os << "\\\""; break;
            case '\\': os << "\\\\"; break;
            case '\b': os << "\\b"; break;
            case '\f': os << "\\f"; break;
            case '\n': os << "\\n"; break;
            case '\r': os << "\\r"; break;
            case '\t': os << "\\t"; break;
            default:
                if (static_cast<unsigned char>(ch) < 0x20U) {
                    constexpr char kHex[] = "0123456789abcdef";
                    os << "\\u00" << kHex[(static_cast<unsigned char>(ch) >> 4U) & 0xFU]
                       << kHex[static_cast<unsigned char>(ch) & 0xFU];
                } else {
                    os.put(ch);
                }
                break;
        }
    }
    os.put('"');
}

void writeSource(std::ostream& os, const RawSource& src) {
    os << "{\"file\":";
    writeJsonStr(os, normalizeSourceFile(kApi.str(src.file)));
    os << ",\"line\":" << src.line << '}';
}

// Clean operator names from GCC display_string_of (e.g. `bool Foo::operator==(const Foo&) const` -> `operator==`)
std::string cleanFuncName(std::string_view raw) {
    const std::size_t opPos = raw.find("operator");
    if (opPos == std::string_view::npos) return std::string(raw);
    std::string_view tail = raw.substr(opPos);
    if (tail.starts_with("operator()")) return "operator()";
    if (tail.starts_with("operator[]")) return "operator[]";
    const std::size_t lparen = tail.find('(');
    if (lparen != std::string_view::npos) {
        tail = tail.substr(0U, lparen);
    }
    while (!tail.empty() && tail.back() == ' ') tail.remove_suffix(1U);
    return std::string(tail);
}

void emitJson(std::ostream& os) {
    // Group fields/bases by typeIdx, enum values by enumIdx, params by funcIdx
    std::vector<std::vector<std::size_t>> typeFields(kApi.types.size());
    for (std::size_t i = 0; i < kApi.fields.size(); ++i) {
        typeFields[kApi.fields[i].typeIdx].push_back(i);
    }
    std::vector<std::vector<std::size_t>> typeBases(kApi.types.size());
    for (std::size_t i = 0; i < kApi.bases.size(); ++i) {
        typeBases[kApi.bases[i].typeIdx].push_back(i);
    }
    std::vector<std::vector<std::size_t>> enumVals(kApi.enums.size());
    for (std::size_t i = 0; i < kApi.enumValues.size(); ++i) {
        enumVals[kApi.enumValues[i].enumIdx].push_back(i);
    }
    std::vector<std::vector<std::size_t>> funcParams(kApi.funcs.size());
    for (std::size_t i = 0; i < kApi.params.size(); ++i) {
        funcParams[kApi.params[i].funcIdx].push_back(i);
    }

    std::size_t fbipCount = 0;
    for (const auto& f : kApi.funcs) {
        if (f.hasExplicitObj) ++fbipCount;
    }

    os << "{\n  \"schema_version\": 1,\n"
       << "  \"generator\": \"stucanvas_api_reflect (C++26 P2996 Reflection)\",\n"
       << "  \"stats\": {\n"
       << "    \"types\": " << kApi.types.size() << ",\n"
       << "    \"enums\": " << kApi.enums.size() << ",\n"
       << "    \"aliases\": " << kApi.aliases.size() << ",\n"
       << "    \"functions\": " << kApi.funcs.size() << ",\n"
       << "    \"fbip_methods\": " << fbipCount << ",\n"
       << "    \"templates\": " << kApi.templates.size() << ",\n"
       << "    \"variables\": " << kApi.variables.size() << "\n"
       << "  },\n";

    // Types
    os << "  \"types\": [\n";
    for (std::size_t ti = 0; ti < kApi.types.size(); ++ti) {
        const auto& t = kApi.types[ti];
        const std::string qual = std::string(kApi.str(t.qualPrefix)) + "::" + std::string(kApi.str(t.name));
        if (ti > 0) os << ",\n";
        os << "    {\"name\":"; writeJsonStr(os, kApi.str(t.name));
        os << ",\"namespace\":"; writeJsonStr(os, kApi.str(t.nsQual));
        os << ",\"qualified\":"; writeJsonStr(os, qual);
        if (!typeBases[ti].empty()) {
            os << ",\"bases\":[";
            for (std::size_t bi = 0; bi < typeBases[ti].size(); ++bi) {
                if (bi > 0) os << ',';
                writeJsonStr(os, cleanDisplayType(kApi.str(kApi.bases[typeBases[ti][bi]].baseType)));
            }
            os << ']';
        }
        os << ",\"fields\":[";
        const auto& fidxs = typeFields[ti];
        for (std::size_t fi = 0; fi < fidxs.size(); ++fi) {
            const auto& fld = kApi.fields[fidxs[fi]];
            const std::string ftype = cleanDisplayType(kApi.str(fld.type));
            if (fi > 0) os << ',';
            os << "{\"name\":"; writeJsonStr(os, kApi.str(fld.name));
            os << ",\"type\":"; writeJsonStr(os, ftype);
            os << ",\"qualified\":"; writeJsonStr(os, qual + "::" + std::string(kApi.str(fld.name)));
            os << ",\"source\":"; writeSource(os, fld.source);
            os << '}';
        }
        os << "],\"source\":"; writeSource(os, t.source);
        os << '}';
    }
    os << "\n  ],\n";

    // Enums
    os << "  \"enums\": [\n";
    for (std::size_t ei = 0; ei < kApi.enums.size(); ++ei) {
        const auto& e = kApi.enums[ei];
        const std::string qual = std::string(kApi.str(e.qualPrefix)) + "::" + std::string(kApi.str(e.name));
        if (ei > 0) os << ",\n";
        os << "    {\"name\":"; writeJsonStr(os, kApi.str(e.name));
        os << ",\"namespace\":"; writeJsonStr(os, kApi.str(e.nsQual));
        os << ",\"qualified\":"; writeJsonStr(os, qual);
        os << ",\"underlying_type\":"; writeJsonStr(os, cleanDisplayType(kApi.str(e.underlyingType)));
        os << ",\"values\":[";
        const auto& vidxs = enumVals[ei];
        for (std::size_t vi = 0; vi < vidxs.size(); ++vi) {
            if (vi > 0) os << ',';
            writeJsonStr(os, kApi.str(kApi.enumValues[vidxs[vi]].name));
        }
        os << "],\"source\":"; writeSource(os, e.source);
        os << '}';
    }
    os << "\n  ],\n";

    // Aliases
    os << "  \"aliases\": [\n";
    for (std::size_t ai = 0; ai < kApi.aliases.size(); ++ai) {
        const auto& a = kApi.aliases[ai];
        const std::string qual = std::string(kApi.str(a.qualPrefix)) + "::" + std::string(kApi.str(a.name));
        const std::string target = cleanDisplayType(kApi.str(a.targetType));
        if (ai > 0) os << ",\n";
        os << "    {\"name\":"; writeJsonStr(os, kApi.str(a.name));
        os << ",\"namespace\":"; writeJsonStr(os, kApi.str(a.nsQual));
        os << ",\"qualified\":"; writeJsonStr(os, qual);
        os << ",\"target_type\":"; writeJsonStr(os, target);
        os << ",\"signature\":"; writeJsonStr(os, "using " + std::string(kApi.str(a.name)) + " = " + target + ";");
        os << ",\"source\":"; writeSource(os, a.source);
        os << '}';
    }
    os << "\n  ],\n";

    // Functions & Methods
    os << "  \"functions\": [\n";
    for (std::size_t fi = 0; fi < kApi.funcs.size(); ++fi) {
        const auto& f = kApi.funcs[fi];
        const std::string fname = cleanFuncName(kApi.str(f.name));
        const std::string qual = (f.ownerQual.len == 0U)
            ? (std::string(kApi.str(f.nsQual)) + "::" + fname)
            : (std::string(kApi.str(f.ownerQual)) + "::" + fname);
        const std::string retStr = cleanDisplayType(kApi.str(f.returnType));
        const auto& pidxs = funcParams[fi];

        std::size_t requiredArgs = 0;
        std::string idParams;
        std::string sig;
        if (f.isStatic) sig += "static ";
        sig += retStr + " " + fname + "(";
        if (f.hasExplicitObj) {
            sig += "this " + cleanDisplayType(kApi.str(f.receiverRawType));
            if (f.receiverName.len > 0U) sig += " " + std::string(kApi.str(f.receiverName));
            if (!pidxs.empty()) sig += ", ";
        }
        for (std::size_t pi = 0; pi < pidxs.size(); ++pi) {
            const auto& p = kApi.params[pidxs[pi]];
            const std::string ptype = cleanDisplayType(kApi.str(p.type));
            if (pi > 0) {
                idParams += ", ";
                sig += ", ";
            }
            idParams += ptype;
            sig += ptype;
            if (p.name.len > 0U) sig += " " + std::string(kApi.str(p.name));
            if (p.hasDefault) sig += " = ...";
            else ++requiredArgs;
        }
        sig += ")";
        if (f.isConst) sig += " const";
        sig += ";";

        const std::string funcId = qual + "(" + idParams + ")" + (f.isConst ? " const" : "");
        if (fi > 0) os << ",\n";
        os << "    {\"id\":"; writeJsonStr(os, funcId);
        os << ",\"namespace\":"; writeJsonStr(os, kApi.str(f.nsQual));
        os << ",\"owner\":"; writeJsonStr(os, kApi.str(f.ownerName));
        os << ",\"owner_qualified\":"; writeJsonStr(os, kApi.str(f.ownerQual));
        os << ",\"name\":"; writeJsonStr(os, fname);
        os << ",\"qualified\":"; writeJsonStr(os, qual);
        os << ",\"kind\":"; writeJsonStr(os, (f.ownerQual.len == 0U) ? "function" : (f.isStatic ? "static_method" : "method"));
        os << ",\"fbip\":" << (f.hasExplicitObj ? "true" : "false");
        os << ",\"static\":" << (f.isStatic ? "true" : "false");
        os << ",\"const\":" << (f.isConst ? "true" : "false");
        os << ",\"chainable\":" << (f.chainable ? "true" : "false");
        if (f.hasExplicitObj) {
            os << ",\"receiver\":{\"type\":"; writeJsonStr(os, cleanDisplayType(kApi.str(f.receiverType)));
            os << ",\"passing\":"; writeJsonStr(os, kApi.str(f.receiverPassing));
            os << '}';
        }
        os << ",\"return_type\":"; writeJsonStr(os, retStr);
        os << ",\"parameters\":[";
        for (std::size_t pi = 0; pi < pidxs.size(); ++pi) {
            const auto& p = kApi.params[pidxs[pi]];
            if (pi > 0) os << ',';
            os << "{\"name\":"; writeJsonStr(os, kApi.str(p.name));
            os << ",\"type\":"; writeJsonStr(os, cleanDisplayType(kApi.str(p.type)));
            os << ",\"has_default\":" << (p.hasDefault ? "true" : "false") << '}';
        }
        os << "],\"required_arguments\":" << requiredArgs;
        os << ",\"signature\":"; writeJsonStr(os, sig);
        os << ",\"source\":"; writeSource(os, f.source);
        os << '}';
    }
    os << "\n  ],\n";

    // Templates (class templates, function templates, method templates, alias templates)
    os << "  \"templates\": [\n";
    for (std::size_t i = 0; i < kApi.templates.size(); ++i) {
        const auto& tm = kApi.templates[i];
        const std::string qual = (tm.ownerQual.len == 0U)
            ? (std::string(kApi.str(tm.nsQual)) + "::" + std::string(kApi.str(tm.name)))
            : (std::string(kApi.str(tm.ownerQual)) + "::" + std::string(kApi.str(tm.name)));
        if (i > 0) os << ",\n";
        os << "    {\"name\":"; writeJsonStr(os, kApi.str(tm.name));
        os << ",\"namespace\":"; writeJsonStr(os, kApi.str(tm.nsQual));
        os << ",\"owner\":"; writeJsonStr(os, kApi.str(tm.ownerName));
        os << ",\"owner_qualified\":"; writeJsonStr(os, kApi.str(tm.ownerQual));
        os << ",\"qualified\":"; writeJsonStr(os, qual);
        os << ",\"kind\":"; writeJsonStr(os, kApi.str(tm.kind));
        os << ",\"source\":"; writeSource(os, tm.source);
        os << '}';
    }
    os << "\n  ],\n";

    // Public constants / variables
    os << "  \"variables\": [\n";
    for (std::size_t i = 0; i < kApi.variables.size(); ++i) {
        const auto& v = kApi.variables[i];
        const std::string qual = (v.ownerQual.len == 0U)
            ? (std::string(kApi.str(v.nsQual)) + "::" + std::string(kApi.str(v.name)))
            : (std::string(kApi.str(v.ownerQual)) + "::" + std::string(kApi.str(v.name)));
        if (i > 0) os << ",\n";
        os << "    {\"name\":"; writeJsonStr(os, kApi.str(v.name));
        os << ",\"namespace\":"; writeJsonStr(os, kApi.str(v.nsQual));
        os << ",\"owner\":"; writeJsonStr(os, kApi.str(v.ownerName));
        os << ",\"qualified\":"; writeJsonStr(os, qual);
        os << ",\"type\":"; writeJsonStr(os, cleanDisplayType(kApi.str(v.type)));
        os << ",\"source\":"; writeSource(os, v.source);
        os << '}';
    }
    os << "\n  ]\n}\n";
}

} // namespace

int main(int argc, char** argv) {
    if (argc > 1) {
        std::ofstream ofs(argv[1], std::ios::binary | std::ios::trunc);
        if (!ofs) {
            std::cerr << "stucanvas_api_reflect: failed to open output file: " << argv[1] << '\n';
            return 1;
        }
        emitJson(ofs);
        return ofs.good() ? 0 : 1;
    }
    emitJson(std::cout);
    return 0;
}
