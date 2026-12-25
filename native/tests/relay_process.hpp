// The local relay (relay/local.js), started with Node for a test and stopped with it.
#pragma once

#include <string>

#ifdef _WIN32
#include <windows.h>
#else
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

struct Relay {
#ifdef _WIN32
    PROCESS_INFORMATION pi{};
    bool start(const std::string& dir, int port) {
        STARTUPINFOA si{};
        si.cb = sizeof si;
        std::string cmd = "node local.js " + std::to_string(port);
        return CreateProcessA(nullptr, cmd.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, dir.c_str(), &si, &pi);
    }
    ~Relay() {
        if (pi.hProcess) { TerminateProcess(pi.hProcess, 0); CloseHandle(pi.hProcess); CloseHandle(pi.hThread); }
    }
#else
    pid_t pid = -1;
    bool start(const std::string& dir, int port) {
        pid = fork();
        if (pid == 0) {
            if (chdir(dir.c_str()) != 0) _exit(127);
            const std::string p = std::to_string(port);
            execlp("node", "node", "local.js", p.c_str(), static_cast<char*>(nullptr));
            _exit(127);
        }
        return pid > 0;
    }
    ~Relay() {
        if (pid > 0) { kill(pid, SIGTERM); waitpid(pid, nullptr, 0); }
    }
#endif
};
