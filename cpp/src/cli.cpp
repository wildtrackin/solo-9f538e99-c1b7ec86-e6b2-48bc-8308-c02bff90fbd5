// Command line front-end for libbearing:
//   bearing_cli request.json            read request JSON from a file
//   bearing_cli -                       read request JSON from stdin
//   bearing_cli --demo                  run a small built-in analyze request
// Output: single JSON document on stdout; diagnostics on stderr.
#include "bearing/bearing.h"

#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <iostream>

static std::string readFile(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot open " + path);
    std::ostringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

int main(int argc, char** argv) {
    try {
        std::string reqText;
        if (argc < 2 || std::string(argv[1]) == "-") {
            std::ostringstream ss;
            ss << std::cin.rdbuf();
            reqText = ss.str();
        } else if (std::string(argv[1]) == "--demo") {
            reqText = R"({"mode":"analyze","h_min":0.1,
              "conditions":[{"W":2.0,"U":1.0},{"W":4.0,"U":0.5}],
              "config":{"scan_step_deg":1.0}})";
        } else if (std::string(argv[1]) == "--version") {
            std::cout << bearing_version() << "\n";
            return 0;
        } else {
            reqText = readFile(argv[1]);
        }
        char* out = bearing_request_json(reqText.c_str());
        if (!out) { std::cerr << "library returned null\n"; return 2; }
        std::cout << out;
        std::cout << "\n";
        bearing_free_string(out);
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "bearing_cli: " << e.what() << "\n";
        return 1;
    }
}
