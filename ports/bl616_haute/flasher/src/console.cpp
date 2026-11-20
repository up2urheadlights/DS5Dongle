#include "console.h"

#include <windows.h>

#include <ctime>
#include <iostream>

namespace haute {

std::wstring widen(const std::string& s) {
    if (s.empty()) return {};
    const int n = MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), nullptr, 0);
    std::wstring w(n, L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), w.data(), n);
    return w;
}

std::string narrow(const std::wstring& w) {
    if (w.empty()) return {};
    const int n = WideCharToMultiByte(CP_UTF8, 0, w.data(), static_cast<int>(w.size()), nullptr, 0, nullptr, nullptr);
    std::string s(n, '\0');
    WideCharToMultiByte(CP_UTF8, 0, w.data(), static_cast<int>(w.size()), s.data(), n, nullptr, nullptr);
    return s;
}

Console::Console() {
    DWORD mode = 0;
    console_out_ = GetConsoleMode(GetStdHandle(STD_OUTPUT_HANDLE), &mode) != 0;
    console_in_ = GetConsoleMode(GetStdHandle(STD_INPUT_HANDLE), &mode) != 0;
}

Console::~Console() {
    if (log_) std::fclose(log_);
}

void Console::open_log(const std::wstring& path) {
    if (log_) std::fclose(log_);
    log_ = nullptr;
    if (_wfopen_s(&log_, path.c_str(), L"ab") != 0) log_ = nullptr;
    log_path_ = log_ ? path : L"";
}

void Console::write_raw(const std::wstring& text) {
    if (console_out_) {
        DWORD n = 0;
        WriteConsoleW(GetStdHandle(STD_OUTPUT_HANDLE), text.data(), static_cast<DWORD>(text.size()), &n, nullptr);
    } else {
        const std::string u = narrow(text);
        std::fwrite(u.data(), 1, u.size(), stdout);
        std::fflush(stdout);
    }
}

void Console::log_only(const std::string& text) {
    if (!log_) return;
    char ts[32];
    const std::time_t now = std::time(nullptr);
    std::tm tm{};
    localtime_s(&tm, &now);
    std::strftime(ts, sizeof ts, "%H:%M:%S ", &tm);
    std::fputs(ts, log_);
    std::fwrite(text.data(), 1, text.size(), log_);
    std::fputs("\r\n", log_);
    std::fflush(log_);
}

void Console::say(const std::wstring& text) {
    end_overwrite();
    write_raw(text + L"\r\n");
    log_only(narrow(text));
}

void Console::overwrite(const std::wstring& text) {
    if (!console_out_) return;  // redirected: no carriage-return animation
    write_raw(L"\r" + text);
    mid_line_ = true;
}

void Console::end_overwrite() {
    if (mid_line_) write_raw(L"\r\n");
    mid_line_ = false;
}

std::wstring Console::read_line() {
    end_overwrite();
    std::wstring line;
    if (console_in_) {
        wchar_t buf[1024];
        DWORD n = 0;
        for (;;) {
            if (!ReadConsoleW(GetStdHandle(STD_INPUT_HANDLE), buf, 1024, &n, nullptr) || n == 0) {
                eof_ = true;
                break;
            }
            line.append(buf, n);
            if (!line.empty() && line.back() == L'\n') break;
        }
    } else {
        std::string s;
        if (std::getline(std::cin, s)) line = widen(s);
        else eof_ = true;
    }
    while (!line.empty() && (line.back() == L'\n' || line.back() == L'\r')) line.pop_back();
    log_only("> " + narrow(line));
    return line;
}

std::wstring Console::ask(const std::wstring& prompt) {
    end_overwrite();
    write_raw(prompt);
    log_only(narrow(prompt));
    return read_line();
}

}  // namespace haute
