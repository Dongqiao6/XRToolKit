// Read-only offline diagnostic. This reuses the exact handover check_start;
// it cannot acquire a review ticket or authorise or connect to the robot.
#include "site.hpp"
#include <cerrno>
#include <cstdlib>
#include <iostream>

int main(int argc, char** argv) {
    if (argc != 8 || (std::string(argv[1]) != "left" && std::string(argv[1]) != "right")) {
        std::cerr << "Usage: site_start_diagnostic left|right J1 J2 J3 J4 J5 J6 (radians)\n";
        return 2;
    }
    test1224::Q q{};
    for (int i = 0; i < 6; ++i) {
        errno = 0; char* end = nullptr;
        q[i] = std::strtod(argv[i + 2], &end);
        if (errno || !end || *end || end == argv[i + 2] || !std::isfinite(q[i])) {
            std::cerr << "invalid joint value\n"; return 2;
        }
    }
    try {
        site::check_start(q, std::string(argv[1]) == "left" ? force_edg::Side::Left : force_edg::Side::Right);
        std::cout << "Diagnostic matched historical start. NOT a review or permission to move.\n";
    } catch (const std::exception& e) {
        std::cerr << "Diagnostic rejected: " << e.what() << ". NOT a review or permission to move.\n";
        return 1;
    }
}
