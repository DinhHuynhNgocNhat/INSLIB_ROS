// SPDX-License-Identifier: AGPL-3.0-or-later
// Step 2: prove that INSLIB (C) links into a C++ program
#include <cstdio>

extern "C" {
#include "nav_suite.h"
}

int main()
{
    static nav_suite_t suite{};   // ~15 kB, zero-initialised, not on the stack
    ins_init_t init{};            // {} = all fields 0 = INSLIB defaults
    ins_options_t opt{};
    opt.auto_init = true;

    const int rc = nav_suite_init(&suite, &init, &opt);
    std::printf("nav_suite_init -> %d (0 = OK), mode = %d (0 = NONE)\n", rc,
                static_cast<int>(nav_suite_get_mode(&suite)));
    return rc == 0 ? 0 : 1;
}
