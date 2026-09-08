#pragma once

// Test-control pipes only. Inter-node state/command delivery still uses DDS.
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <cerrno>
#include <csignal>
#include <fcntl.h>
#include <poll.h>
#include <sys/wait.h>
#include <unistd.h>
#endif
#include <chrono>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

namespace formation_test {
#ifdef _WIN32
using NativeHandle = HANDLE;
inline NativeHandle invalidHandle() { return nullptr; }
inline void closeHandle(NativeHandle h) { if (h) CloseHandle(h); }
inline std::uint64_t handleNumber(NativeHandle h) { return reinterpret_cast<ULONG_PTR>(h); }
inline NativeHandle parseHandle(const char* s) {
    return reinterpret_cast<HANDLE>(static_cast<ULONG_PTR>(std::stoull(s)));
}
inline unsigned long processId() { return GetCurrentProcessId(); }
#else
using NativeHandle = int;
inline NativeHandle invalidHandle() { return -1; }
inline void closeHandle(NativeHandle h) { if (h >= 0) close(h); }
inline std::uint64_t handleNumber(NativeHandle h) { return static_cast<std::uint64_t>(h); }
inline NativeHandle parseHandle(const char* s) { return std::stoi(s); }
inline unsigned long processId() { return static_cast<unsigned long>(getpid()); }
#endif

class Handle {
public:
    NativeHandle value = invalidHandle();
    Handle() = default;
    Handle(const Handle&) = delete;
    Handle& operator=(const Handle&) = delete;
    ~Handle() { reset(); }
    void reset() { closeHandle(value); value = invalidHandle(); }
};

inline void require(bool ok, const char* why) {
    if (!ok) throw std::runtime_error(why);
}

// Both ends run the same executable: native scalar representation is intentional.
// Never send C++ objects, pointers, strings or whole padded structs over the pipe.
struct Bytes {
    std::vector<unsigned char> data;
    std::size_t cursor = 0;
    template<class T> void put(const T& value) {
        static_assert(std::is_arithmetic<T>::value, "control protocol accepts scalars only");
        const auto* p = reinterpret_cast<const unsigned char*>(&value);
        data.insert(data.end(), p, p + sizeof(T));
    }
    template<class T> T get() {
        static_assert(std::is_arithmetic<T>::value, "control protocol accepts scalars only");
        require(cursor <= data.size() && sizeof(T) <= data.size() - cursor, "truncated worker response");
        T value;
        std::memcpy(&value, data.data() + cursor, sizeof(T));
        cursor += sizeof(T);
        return value;
    }
    void end() const { require(cursor == data.size(), "unexpected worker response tail"); }
};

inline void transfer(NativeHandle pipe, unsigned char* data, std::size_t length,
                     bool writing, int timeout_ms) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (length != 0) {
        if (timeout_ms > 0 && std::chrono::steady_clock::now() >= deadline)
            throw std::runtime_error("formation worker response timed out");
#ifdef _WIN32
        DWORD available = 0;
        if (!writing) {
            require(PeekNamedPipe(pipe, nullptr, 0, nullptr, &available, nullptr) != FALSE,
                    "formation worker pipe closed (see child crash output)");
            if (available == 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }
        }
        const DWORD requested = static_cast<DWORD>(writing || length < available ? length : available);
        DWORD count = 0;
        const BOOL ok = writing ? WriteFile(pipe, data, requested, &count, nullptr)
                                : ReadFile(pipe, data, requested, &count, nullptr);
        require(ok != FALSE && count != 0, "formation worker pipe I/O failed");
#else
        pollfd fd = {pipe, static_cast<short>(writing ? POLLOUT : POLLIN), 0};
        const int ready = poll(&fd, 1, 20);
        if (ready < 0 && errno == EINTR) continue;
        require(ready >= 0, "formation worker pipe poll failed");
        if (ready == 0) continue;
        const ssize_t count = writing ? write(pipe, data, length) : read(pipe, data, length);
        if (count < 0 && errno == EINTR) continue;
        require(count > 0, "formation worker pipe closed (see child crash output)");
#endif
        data += count;
        length -= static_cast<std::size_t>(count);
    }
}

inline void sendMessage(NativeHandle pipe, std::uint32_t operation, Bytes payload) {
    require(payload.data.size() <= 65536, "oversized worker request");
    Bytes frame;
    frame.put<std::uint32_t>(0x464f524d);
    frame.put(operation);
    frame.put(static_cast<std::uint32_t>(payload.data.size()));
    frame.data.insert(frame.data.end(), payload.data.begin(), payload.data.end());
    transfer(pipe, frame.data.data(), frame.data.size(), true, 10000);
}
inline Bytes receiveMessage(NativeHandle pipe, std::uint32_t& operation, int timeout_ms) {
    Bytes header;
    header.data.resize(12);
    transfer(pipe, header.data.data(), header.data.size(), false, timeout_ms);
    require(header.get<std::uint32_t>() == 0x464f524d, "invalid worker message tag");
    operation = header.get<std::uint32_t>();
    const auto size = header.get<std::uint32_t>();
    require(size <= 65536, "oversized worker response");
    Bytes payload;
    payload.data.resize(size);
    transfer(pipe, payload.data.data(), size, false, timeout_ms);
    return payload;
}

class WorkerProcess {
    Handle input_, output_;
#ifdef _WIN32
    Handle process_, job_;
#else
    pid_t pid_ = -1;
#endif
    bool finished_ = false;
public:
    WorkerProcess() = default;
    WorkerProcess(const WorkerProcess&) = delete;
    WorkerProcess& operator=(const WorkerProcess&) = delete;
    ~WorkerProcess() {
        // Failure cleanup only. Success must use finish() and verify exit status.
#ifdef _WIN32
        if (!finished_ && process_.value) {
            TerminateProcess(process_.value, 99);
            WaitForSingleObject(process_.value, 2000);
        }
#else
        if (pid_ > 0) {
            kill(pid_, SIGKILL);
            while (waitpid(pid_, nullptr, 0) < 0 && errno == EINTR) {}
        }
#endif
    }
    void launch(const std::string& executable, std::uint32_t domain) {
        Handle child_input, child_output;
#ifdef _WIN32
        SECURITY_ATTRIBUTES attributes = {sizeof(SECURITY_ATTRIBUTES), nullptr, TRUE};
        require(CreatePipe(&child_input.value, &input_.value, &attributes, 131072) != FALSE,
                "CreatePipe request failed");
        require(CreatePipe(&output_.value, &child_output.value, &attributes, 131072) != FALSE,
                "CreatePipe response failed");
        require(SetHandleInformation(input_.value, HANDLE_FLAG_INHERIT, 0) != FALSE &&
                SetHandleInformation(output_.value, HANDLE_FLAG_INHERIT, 0) != FALSE,
                "SetHandleInformation failed");
        job_.value = CreateJobObjectA(nullptr, nullptr);
        require(job_.value != nullptr, "CreateJobObject failed");
        JOBOBJECT_EXTENDED_LIMIT_INFORMATION limits = {};
        limits.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
        require(SetInformationJobObject(job_.value, JobObjectExtendedLimitInformation,
                    &limits, sizeof(limits)) != FALSE, "SetInformationJobObject failed");
#else
        std::signal(SIGPIPE, SIG_IGN);
        int request[2], response[2];
        require(pipe(request) == 0, "request pipe failed");
        child_input.value = request[0]; input_.value = request[1];
        require(pipe(response) == 0, "response pipe failed");
        output_.value = response[0]; child_output.value = response[1];
        for (int fd : {request[0], request[1], response[0], response[1]})
            require(fcntl(fd, F_SETFD, FD_CLOEXEC) == 0, "pipe close-on-exec failed");
#endif
        const std::string domain_arg = std::to_string(domain);
        const std::string read_arg = std::to_string(handleNumber(child_input.value));
        const std::string write_arg = std::to_string(handleNumber(child_output.value));
#ifdef _WIN32
        const std::string command = "\"" + executable + "\" --formation-worker " +
            domain_arg + " " + read_arg + " " + write_arg;
        std::vector<char> mutable_command(command.begin(), command.end());
        mutable_command.push_back('\0');
        STARTUPINFOA startup = {};
        startup.cb = sizeof(startup);
        PROCESS_INFORMATION information = {};
        require(CreateProcessA(executable.c_str(), mutable_command.data(), nullptr, nullptr,
                    TRUE, CREATE_SUSPENDED, nullptr, nullptr, &startup, &information) != FALSE,
                "CreateProcess formation worker failed");
        process_.value = information.hProcess;
        Handle thread; thread.value = information.hThread;
        require(AssignProcessToJobObject(job_.value, process_.value) != FALSE,
                "AssignProcessToJobObject failed");
        require(ResumeThread(thread.value) != static_cast<DWORD>(-1), "ResumeThread failed");
#else
        pid_ = fork();
        require(pid_ >= 0, "formation worker fork failed");
        if (pid_ == 0) {
            if (fcntl(child_input.value, F_SETFD, 0) == 0 &&
                fcntl(child_output.value, F_SETFD, 0) == 0)
                execl(executable.c_str(), executable.c_str(), "--formation-worker",
                    domain_arg.c_str(), read_arg.c_str(), write_arg.c_str(), static_cast<char*>(nullptr));
            _exit(127); // exec failed; never used for a successful test or DDS shutdown.
        }
#endif
    }
    Bytes call(std::uint32_t operation, const Bytes& input = Bytes()) const {
        require(!finished_, "request after worker process exit");
        try {
            sendMessage(input_.value, operation, input);
            std::uint32_t reply = 0;
            Bytes result = receiveMessage(output_.value, reply, 10000);
            require(reply == operation, "worker response operation mismatch");
            return result;
        } catch (const std::exception& e) {
#ifdef _WIN32
            const auto pid = GetProcessId(process_.value);
            DWORD exit_code = STILL_ACTIVE;
            const bool has_exit_code = GetExitCodeProcess(process_.value, &exit_code) != FALSE;
            const std::string exit_status = has_exit_code ? std::to_string(exit_code) : "unavailable";
#else
            const auto pid = pid_;
            const std::string exit_status = "see worker output";
#endif
            throw std::runtime_error("formation worker pid=" + std::to_string(pid) +
                " operation=" + std::to_string(operation) + " exit_code=" + exit_status + ": " + e.what());
        }
    }
    void finish() {
#ifdef _WIN32
        require(WaitForSingleObject(process_.value, 10000) == WAIT_OBJECT_0,
                "formation worker did not exit after normal shutdown");
        DWORD code = 1;
        require(GetExitCodeProcess(process_.value, &code) != FALSE, "GetExitCodeProcess failed");
        finished_ = true;
        require(code == 0, "formation worker failed during shutdown/destruction");
#else
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        int status = 0;
        while (true) {
            const auto result = waitpid(pid_, &status, WNOHANG);
            if (result == pid_) break;
            if (result < 0 && errno == EINTR) continue;
            require(result >= 0, "waitpid failed");
            require(std::chrono::steady_clock::now() < deadline, "formation worker exit timed out");
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        pid_ = -1; finished_ = true;
        require(WIFEXITED(status) && WEXITSTATUS(status) == 0,
                "formation worker failed during shutdown/destruction");
#endif
    }
};
} // namespace formation_test
