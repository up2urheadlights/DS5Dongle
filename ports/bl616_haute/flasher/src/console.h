// Console text in and out (UTF-16 to the console, UTF-8 when redirected), and
// a copy of every line in the session log file.
#pragma once

#include <cstdint>
#include <cstdio>
#include <string>

namespace haute {

std::wstring widen(const std::string& s);   // UTF-8 -> UTF-16
std::string narrow(const std::wstring& s);  // UTF-16 -> UTF-8

class Console {
public:
    Console();
    ~Console();
    void open_log(const std::wstring& path);
    const std::wstring& log_path() const { return log_path_; }
    // A full line (newline added), to the screen and the log.
    void say(const std::wstring& text);
    void say(const std::string& text) { say(widen(text)); }
    // Text that stays on the current line and is overwritten by the next
    // progress update; not logged.
    void overwrite(const std::wstring& text);
    void end_overwrite();
    std::wstring read_line();
    void wait_enter(const std::wstring& prompt) { ask(prompt); }
    // Prints the prompt (no newline) and returns the line typed.
    std::wstring ask(const std::wstring& prompt);
    void log_only(const std::string& text);
    // Input has ended (closed console or redirected stdin at its end).
    bool at_eof() const { return eof_; }

private:
    bool eof_ = false;
    void write_raw(const std::wstring& text);
    std::FILE* log_ = nullptr;
    std::wstring log_path_;
    bool console_out_ = false;
    bool console_in_ = false;
    bool mid_line_ = false;
};

}  // namespace haute
