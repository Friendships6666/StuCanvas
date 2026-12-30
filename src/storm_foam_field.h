#pragma once

namespace stucanvas::storm {
namespace {
inline int runFoamChild(const std::filesystem::path& exe, const std::filesystem::path& cwd,
                        const std::filesystem::path& prefix, std::string* errOut) {
    const int rc=runSolver(cwd,{exe.string()},
        {"LD_LIBRARY_PATH="+(prefix/"lib").string(),"WM_PROJECT_DIR="+(prefix/"share/openfoam").string()},
        "/dev/null",".foam_stderr.log");
    if (rc && errOut) {
        std::ifstream log(cwd/".foam_stderr.log",std::ios::ate);
        const auto end=log.tellg();
        errOut->clear();
        if (end>0) {
            log.seekg(std::max<std::streamoff>(0,static_cast<std::streamoff>(end)-600));
            errOut->assign(std::istreambuf_iterator<char>(log),std::istreambuf_iterator<char>());
        }
    }
    return rc;
}

// The solver writes ASCII fields. Read only the internal declaration, including
// its terminator, so a truncated list cannot consume another patch's values.
template<class T>
bool parseFoamField(const std::filesystem::path& path, std::size_t count, std::vector<T>& values) {
    std::ifstream input(path);
    if (!input) return false;
    std::string token;
    while (input >> token && token != "internalField") {}
    if (!(input >> token)) return false;
    auto take = [&](char expected) {
        char c{};
        return (input >> c) && c == expected;
    };
    auto read = [&](T& value) -> bool {
        if constexpr (std::is_same_v<T, double>) {
            return (input >> value) && std::isfinite(value);
        } else {
            if (!take('(')) return false;
            for (double& v : value)
                if (!(input >> v) || !std::isfinite(v)) return false;
            return take(')');
        }
    };
    if (token == "uniform") {
        T v{};
        if (!read(v) || !take(';')) return false;
        values.assign(count, v);
        return true;
    }
    std::size_t size{};
    if (token != "nonuniform" || !(input >> token >> size) || size != count ||
        token != (std::is_same_v<T, double> ? "List<scalar>" : "List<vector>") || !take('('))
        return false;
    values.resize(count);
    for (auto& v : values)
        if (!read(v)) return false;
    return take(')') && take(';');
}

} // namespace
} // namespace stucanvas::storm
