#pragma once

namespace stucanvas::storm {
namespace {
// Build the environment in the parent. No allocation, setenv or stdio
// flushing in a forked copy of a potentially multithreaded host.
inline int runSolver(const std::filesystem::path& cwd, std::vector<std::string> args,
                     std::vector<std::string> overrides, const char* output, const char* errors) {
    std::vector<char*> argv, env;
    for (auto& arg : args) argv.push_back(arg.data());
    argv.push_back(nullptr);
    for (auto& var : overrides) env.push_back(var.data());
    for (char** e=::environ; e && *e; ++e) {
        const std::string_view entry(*e);
        if (std::ranges::none_of(overrides,[&](const std::string& v){
            return entry.starts_with(std::string_view(v).substr(0,v.find('=')+1));
        })) env.push_back(*e);
    }
    env.push_back(nullptr);
    posix_spawn_file_actions_t actions;
    if (::posix_spawn_file_actions_init(&actions)) return -1;
    constexpr int flags=O_WRONLY|O_CREAT|O_TRUNC;
    pid_t pid{};
    const bool failed=::posix_spawn_file_actions_addchdir_np(&actions,cwd.c_str()) ||
        ::posix_spawn_file_actions_addopen(&actions,STDOUT_FILENO,output,flags,0600) ||
        (errors ? ::posix_spawn_file_actions_addopen(&actions,STDERR_FILENO,errors,flags,0600)
                : ::posix_spawn_file_actions_adddup2(&actions,STDOUT_FILENO,STDERR_FILENO)) ||
        ::posix_spawn(&pid,argv.front(),&actions,nullptr,argv.data(),env.data());
    ::posix_spawn_file_actions_destroy(&actions);
    if (failed) return -1;
    int status{};
    while (::waitpid(pid,&status,0)<0)
        if (errno!=EINTR) return -1;
    if (WIFEXITED(status)) return WEXITSTATUS(status);
    return WIFSIGNALED(status) ? 128+WTERMSIG(status) : 1;
}
}
}
