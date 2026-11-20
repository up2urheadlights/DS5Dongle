#include "serial_port.h"

#include <windows.h>
#include <devguid.h>
#include <setupapi.h>

#include <algorithm>
#include <cwctype>

namespace haute {
namespace {

std::string last_error_text(const char* what) {
    return std::string(what) + " (Windows error " + std::to_string(GetLastError()) + ")";
}

}  // namespace

SerialPort::SerialPort(const std::wstring& name) {
    const std::wstring path = L"\\\\.\\" + name;
    HANDLE h = CreateFileW(path.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
    if (h == INVALID_HANDLE_VALUE) throw IoError(last_error_text("could not open the serial port"));
    h_ = h;
    DCB dcb{};
    dcb.DCBlength = sizeof dcb;
    if (!GetCommState(h, &dcb)) {
        CloseHandle(h);
        h_ = nullptr;
        throw IoError(last_error_text("could not read the serial port settings"));
    }
    dcb.BaudRate = 2000000;
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE;
    dcb.fParity = FALSE;
    dcb.fOutxCtsFlow = FALSE;
    dcb.fOutxDsrFlow = FALSE;
    dcb.fDsrSensitivity = FALSE;
    dcb.fOutX = FALSE;
    dcb.fInX = FALSE;
    dcb.fNull = FALSE;
    dcb.fAbortOnError = FALSE;
    dcb.fDtrControl = DTR_CONTROL_ENABLE;
    dcb.fRtsControl = RTS_CONTROL_ENABLE;
    if (!SetCommState(h, &dcb)) {
        CloseHandle(h);
        h_ = nullptr;
        throw IoError(last_error_text("could not set up the serial port"));
    }
    SetupComm(h, 65536, 65536);
    PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);
}

SerialPort::~SerialPort() {
    if (h_) CloseHandle(static_cast<HANDLE>(h_));
}

void SerialPort::write(std::span<const uint8_t> data) {
    size_t off = 0;
    while (off < data.size()) {
        DWORD n = 0;
        const DWORD want = static_cast<DWORD>(std::min<size_t>(data.size() - off, 65536));
        if (!WriteFile(static_cast<HANDLE>(h_), data.data() + off, want, &n, nullptr) || n == 0) {
            throw IoError(last_error_text("the adapter's serial port stopped accepting data"));
        }
        off += n;
    }
}

size_t SerialPort::read(uint8_t* buf, size_t n, uint32_t timeout_ms) {
    if (n == 0) return 0;
    // One ReadFile returns when n bytes have arrived or the total timeout has
    // passed (ReadTotalTimeoutConstant; no interval or per-byte timeout).
    if (timeout_ms != cur_timeout_) {
        COMMTIMEOUTS to{};
        to.ReadIntervalTimeout = 0;
        to.ReadTotalTimeoutMultiplier = 0;
        to.ReadTotalTimeoutConstant = timeout_ms ? timeout_ms : 1;
        to.WriteTotalTimeoutConstant = 3000;
        if (!SetCommTimeouts(static_cast<HANDLE>(h_), &to)) {
            throw IoError(last_error_text("could not set the serial port timeout"));
        }
        cur_timeout_ = timeout_ms;
    }
    DWORD got = 0;
    if (!ReadFile(static_cast<HANDLE>(h_), buf, static_cast<DWORD>(n), &got, nullptr)) {
        throw IoError(last_error_text("the adapter's serial port went away"));
    }
    return got;
}

void SerialPort::purge() { PurgeComm(static_cast<HANDLE>(h_), PURGE_RXCLEAR); }

void SerialPort::set_dtr(bool on) { EscapeCommFunction(static_cast<HANDLE>(h_), on ? SETDTR : CLRDTR); }

void SerialPort::set_rts(bool on) { EscapeCommFunction(static_cast<HANDLE>(h_), on ? SETRTS : CLRRTS); }

void SerialPort::sleep_ms(uint32_t ms) { Sleep(ms); }

bool hardware_id_matches(const std::wstring& id) {
    std::wstring u = id;
    std::transform(u.begin(), u.end(), u.begin(), [](wchar_t c) { return static_cast<wchar_t>(std::towupper(c)); });
    return u.find(L"VID_349B&PID_6160") != std::wstring::npos;
}

std::vector<RomPort> find_rom_ports() {
    std::vector<RomPort> out;
    HDEVINFO set = SetupDiGetClassDevsW(&GUID_DEVCLASS_PORTS, nullptr, nullptr, DIGCF_PRESENT);
    if (set == INVALID_HANDLE_VALUE) return out;
    SP_DEVINFO_DATA dev{};
    dev.cbSize = sizeof dev;
    for (DWORD i = 0; SetupDiEnumDeviceInfo(set, i, &dev); ++i) {
        wchar_t ids[2048] = {};
        DWORD type = 0;
        if (!SetupDiGetDeviceRegistryPropertyW(set, &dev, SPDRP_HARDWAREID, &type,
                                               reinterpret_cast<PBYTE>(ids), sizeof ids - 2 * sizeof(wchar_t),
                                               nullptr)) {
            continue;
        }
        bool match = false;
        for (const wchar_t* p = ids; *p; p += wcslen(p) + 1) {
            if (hardware_id_matches(p)) match = true;
        }
        if (!match) continue;
        HKEY key = SetupDiOpenDevRegKey(set, &dev, DICS_FLAG_GLOBAL, 0, DIREG_DEV, KEY_READ);
        if (key == INVALID_HANDLE_VALUE) continue;
        wchar_t name[64] = {};
        DWORD size = sizeof name - sizeof(wchar_t);
        DWORD vt = 0;
        const LONG r = RegQueryValueExW(key, L"PortName", nullptr, &vt, reinterpret_cast<LPBYTE>(name), &size);
        RegCloseKey(key);
        if (r != ERROR_SUCCESS || vt != REG_SZ || wcsncmp(name, L"COM", 3) != 0) continue;
        RomPort port;
        port.com = name;
        wchar_t friendly[256] = {};
        if (SetupDiGetDeviceRegistryPropertyW(set, &dev, SPDRP_FRIENDLYNAME, nullptr,
                                              reinterpret_cast<PBYTE>(friendly),
                                              sizeof friendly - sizeof(wchar_t), nullptr)) {
            port.description = friendly;
        }
        out.push_back(port);
    }
    SetupDiDestroyDeviceInfoList(set);
    return out;
}

}  // namespace haute
