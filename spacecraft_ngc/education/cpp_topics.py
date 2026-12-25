"""
Education topics for Phase 3: C++ for flight software.
Same shape as content.TOPICS (merged into it there).

Every example is from fsw_cpp/ in this repository, and the numbers were measured
there (g++ 13, x86-64, -O2): object sizes, step time, the back-to-back results.
"""

CPP_TOPICS = {
    "cpp_flight_rules": {
        "title": "C++ for Flight Software: Memory, Errors and Rules",
        "icon": "🛰",
        "sections": [
            {
                "heading": "Why flight software is written in C or C++",
                "body": (
                    "A flight computer has a fixed processor budget, a few megabytes of memory, and no "
                    "operator to restart a program that stalls.  Compiled C++ runs the same "
                    "algorithm far faster: here one flight-software step takes 4 µs in C++ and 590 µs "
                    "in Python.  It also uses memory you can count before launch, and "
                    "has no garbage collector that pauses at a time it chooses.\n\n"
                    "The price is that C++ checks little at run time.  An array read past its end, a "
                    "pointer to an object that no longer exists, or an integer that wraps around does "
                    "not stop the program: it gives a wrong number.  Flight C++ is therefore written "
                    "to a subset of the language, with rules that make these errors impossible by "
                    "design or visible to the compiler."
                ),
                "key_points": [
                    "C++: fast, predictable memory, no garbage collector.",
                    "Most C++ errors give wrong numbers, not a crash with a message.",
                    "Flight code uses a restricted subset so the compiler catches what run time will not.",
                ],
            },
            {
                "heading": "No heap memory after start-up",
                "body": (
                    "`new`, `std::vector` growth and `Eigen::MatrixXd` take memory from the heap at run "
                    "time.  An allocation can fail, and on a fragmented heap it can take an unbounded "
                    "time, so flight rules allow allocation only during initialization.\n\n"
                    "fsw_cpp/ has none at all.  Matrices are fixed-size Eigen types (`Matrix<double, 6, "
                    "6>`) whose size is part of the type, arrays are `std::array`, and the one Fsw "
                    "object is a static variable in the process, allocated when the program loads.  "
                    "Its size is known at compile time: 19,888 bytes, of which the onboard IGRF model "
                    "is 6,408, the mode manager 5,152 and the orbit filter 1,552.\n\n"
                    "Claiming 'no allocation' is not enough: tests/test_fsw.cpp replaces the global "
                    "`operator new` with a counting version and runs every estimator with every control "
                    "law for 300 steps.  The count must be zero.  A second test allocates once on "
                    "purpose and checks the counter sees it, so the first test cannot pass by mistake."
                ),
                "key_points": [
                    "Fixed-size types (std::array, Eigen fixed matrices) never touch the heap.",
                    "Static storage: big objects allocated once at load, not on a small stack.",
                    "Prove it: count allocations in a test, and test the counter.",
                ],
            },
            {
                "heading": "Errors as values, not exceptions",
                "body": (
                    "A C++ exception jumps out of any number of functions to the nearest handler.  The "
                    "jump's cost and its path through the code are hard to bound, so flight builds turn "
                    "exceptions off (-fno-exceptions) and functions return their status instead.\n\n"
                    "Fsw::init returns an InitStatus.  It is marked [[nodiscard]], so the compiler "
                    "warns if a caller ignores it.  init validates the whole table before it changes "
                    "anything, so a rejected table leaves the old configuration intact.\n\n"
                    "Validation matters most at a boundary.  Bytes from a link can hold any value: an "
                    "enum byte of 200 unpacks into an `enum class` with no complaint, because "
                    "static_cast does not check.  init range-checks every enum, the period (with "
                    "!(dt > 0), which is also true for NaN), the wheel count and the IGRF degree.  The "
                    "process replies with FswInitResult, so Python reports 'IGRF degree outside 1 to "
                    "IGRF_NMAX' instead of a closed pipe with no reason."
                ),
                "key_points": [
                    "No exceptions in flight code: return a status, mark it [[nodiscard]].",
                    "Validate everything at the boundary; trust it inside.",
                    "!(x > 0) rejects NaN; x <= 0 does not.",
                ],
            },
            {
                "heading": "Coding standards: Power of 10 and MISRA",
                "body": (
                    "JPL's 'Power of 10' (Holzmann, 2006) is ten rules for safety-critical code.  The "
                    "main ones, and where fsw_cpp/ follows them:\n"
                    "  1. Simple control flow: no goto, no recursion.  (None here.)\n"
                    "  2. Every loop has a fixed upper bound.  (The IGRF loops end at IGRF_NMAX.)\n"
                    "  3. No dynamic memory after initialization.  (Tested.)\n"
                    "  4. Functions short enough to fit on one page.\n"
                    "  5. Assertions on conditions that must hold.  (Eigen's are left on.)\n"
                    "  6. Data in the smallest possible scope.  (Unnamed namespaces, locals.)\n"
                    "  7. Check every return value.  ([[nodiscard]].)\n"
                    "  8. Little preprocessor use.  (constexpr instead of #define.)\n"
                    "  9. Limited pointer use.  (One non-owning pointer per estimator.)\n"
                    "  10. All warnings on, treated as errors.  (-Wall -Wextra -Wconversion -Werror.)\n\n"
                    "MISRA C++ and AUTOSAR C++14 are longer standards with the same goals, used in "
                    "automotive and aerospace and checked by static-analysis tools."
                ),
                "key_points": [
                    "Power of 10: bounded loops, no recursion, no heap after init, check returns.",
                    "-Werror turns every warning into a build failure.",
                    "Standards exist so code can be checked by tools, not only by reviewers.",
                ],
            },
        ],
        "worked_example": (
            "Memory budget of the flight software (sizeof, measured)\n\n"
            "  Fsw (everything the flight software keeps)   19,888 bytes\n"
            "    OnboardField (IGRF tables)                   6,408\n"
            "    FswParams (a copy of the table)              4,904\n"
            "    ModeManager (modes, guidance, queue, FDIR)   5,152\n"
            "    Navigator (9-state orbit filter)             1,552\n"
            "    MekfEstimator (filter + tuning)                720\n"
            "    Controller (every law's state)                 640\n"
            "  One step's local data (Knowledge)                432\n\n"
            "The Navigator is mostly matrices: its 9×9 covariance (648 bytes), the 6×9 "
            "measurement matrix H (432) and the 6×6 fix noise R (288).  Fixed-size Eigen types "
            "keep them inside the object, so the filter allocates nothing; the price is that the "
            "size is fixed when the code is compiled, so a filter with more states is a new type.\n\n"
            "A Controller holds the state of every law it can run, whichever is selected: "
            "the 392-byte pointing controller (three gain matrices and the integral) is in each "
            "of the mode manager's four controllers.  That is 1,568 bytes for simplicity, and "
            "the memory is fixed at compile time.  A std::variant would hold only the largest "
            "law's state, at the cost of a visit on every step.\n\n"
            "FswParams is 4,904 bytes in memory but 4,824 on the wire.  The compiler pads the "
            "struct so each double starts on an 8-byte boundary; the wire format packs fields "
            "with no gaps.  This is why messages are packed field by field (messages.hpp) and "
            "never copied as raw struct memory."
        ),
    },

    "cpp_types": {
        "title": "C++ Types: Values, References, const and Lifetimes",
        "icon": "🔧",
        "sections": [
            {
                "heading": "Values and references",
                "body": (
                    "In Python every variable refers to an object.  In C++ a variable is the object: "
                    "`Vec3 a = b;` copies b's three doubles, and changing a leaves b unchanged.  Copies "
                    "of small fixed-size types are cheap and remove a whole class of bugs, so Knowledge "
                    "and ControlInputs are plain structs passed around by value.\n\n"
                    "A reference (`const Mat6& P`) is another name for an existing object: no copy.  "
                    "Functions take larger inputs as const references, and `const` means the function "
                    "cannot change them.  A const member function (`const Quat& q() const`) promises "
                    "not to change its object, so it can be called on a const Mekf."
                ),
                "key_points": [
                    "Assignment copies in C++; there is no shared-object aliasing by default.",
                    "Pass large inputs as const references; return small results by value.",
                    "const on a member function: it does not change the object.",
                ],
            },
            {
                "heading": "Lifetimes: views that do not own",
                "body": (
                    "Some types point at memory they do not own: references, pointers, std::span, "
                    "Eigen::Map.  They are only valid while the owner exists.  A span over a local "
                    "array returned from a function refers to memory that is gone; the program reads "
                    "whatever is there next.\n\n"
                    "The estimators keep a pointer to the Fsw's OnboardField.  That is safe because "
                    "both are members of the same Fsw object and are destroyed together.  Copying an "
                    "Fsw would be a trap: the copy's estimators would still point at the original's "
                    "field.  When a class holds a pointer into itself, copying it must be either "
                    "forbidden or written explicitly.  Fsw forbids it (`Fsw(const Fsw&) = delete;`), so the "
                    "mistake does not compile."
                ),
                "key_points": [
                    "References, pointers, span and Map do not own their data.",
                    "A view must not outlive what it views.",
                    "A class that points into itself needs care when copied.",
                ],
            },
            {
                "heading": "RAII: cleanup tied to scope",
                "body": (
                    "RAII (resource acquisition is initialization) means an object acquires a resource "
                    "in its constructor and releases it in its destructor, which runs when the object "
                    "goes out of scope, on every path out.  A std::ifstream closes its file; a "
                    "std::unique_ptr frees its memory; a lock guard releases its mutex.  No 'finally' "
                    "block is needed, and no path can forget the cleanup.\n\n"
                    "Python has the same idea in `with` blocks.  The C++ process here owns no files or "
                    "locks after start-up, so it needs no cleanup code; the Python side closes the "
                    "process's pipes in CppProcess.close."
                ),
                "key_points": [
                    "Constructor acquires, destructor releases, on every exit path.",
                    "unique_ptr, fstream and lock_guard are RAII types.",
                    "Fewer resources held → less cleanup to get wrong.",
                ],
            },
            {
                "heading": "Integer traps",
                "body": (
                    "Unsigned integers wrap: `std::size_t n = 1; n - 2` is 18,446,744,073,709,551,615, "
                    "not −1.  The IGRF recursion uses P[n − 2], which is safe only because the loop "
                    "starts at n = 2.  Sizes and indices are unsigned in C++, so mixing them with signed "
                    "arithmetic is a common source of wrong indices.\n\n"
                    "Arithmetic on small types promotes them to int: `uint8_t + int` is an int, so "
                    "`nis_dof + 2` must be cast back to uint8_t.  -Wconversion and -Wsign-conversion "
                    "report each such implicit change, which is why they are on."
                ),
                "key_points": [
                    "Unsigned subtraction below zero wraps to a huge number.",
                    "uint8_t + int is an int (integer promotion).",
                    "-Wconversion makes every narrowing conversion visible.",
                ],
            },
        ],
        "worked_example": (
            "Why the estimator holds a pointer, not a copy, of the field model\n\n"
            "  RateFromGyro::init(const FswParams& p, const OnboardField& field)\n"
            "      field_ = &field;            // address of the Fsw's member\n\n"
            "A copy would cost 6,408 bytes per estimator and could come to differ from the one "
            "Fsw::init loads.  A reference member would make the class impossible to assign.  A "
            "pointer is small and assignable, and its rule is stated in the header: the owner must "
            "outlive the estimator.  Here both are members of one Fsw, so the rule holds by "
            "construction."
        ),
    },

    "cpp_eigen": {
        "title": "Eigen: Linear Algebra Without Surprises",
        "icon": "🧊",
        "sections": [
            {
                "heading": "Fixed-size types and expression templates",
                "body": (
                    "Eigen is a header-only C++ library for vectors and matrices.  `Matrix<double, 6, 6>` "
                    "has its size in the type: it lives inline, needs no allocation, and its loops are "
                    "unrolled by the compiler.  `MatrixXd` has a size chosen at run time and allocates; "
                    "flight code avoids it.\n\n"
                    "`A * B + C` does not compute anything when written.  Eigen builds an expression "
                    "object and evaluates it only when it is assigned to a matrix, which lets it fuse "
                    "loops and skip temporaries.  The trap is `auto`: `auto P_new = Phi * P * Phi.transpose();` "
                    "stores the expression, not the result, and it still refers to P.  If P changes "
                    "before P_new is read, P_new gives different numbers.  mekf.cpp writes the type "
                    "(`const Mat6 P_new = ...`) every time."
                ),
                "key_points": [
                    "Fixed-size Eigen types: no heap, size checked at compile time.",
                    "Eigen expressions are evaluated on assignment.",
                    "Do not store an Eigen expression in `auto`; name the matrix type.",
                ],
            },
            {
                "heading": "Aliasing",
                "body": (
                    "Aliasing is reading and writing the same matrix in one expression.  Eigen "
                    "evaluates element-wise expressions in place, element by element.  So "
                    "`P = 0.5 * (P + P.transpose());` reads P(j, i) after it has overwritten P(i, j), "
                    "and the result is not symmetric.  A release build gives no error.\n\n"
                    "Matrix products are the exception: Eigen evaluates `P = A * P` into a temporary on "
                    "its own, because a product almost always aliases.  The rule: for element-wise "
                    "expressions that use the target on the right side, evaluate into a new matrix "
                    "first (or call .eval()).  mekf.cpp's symmetrize() does this, and a test checks "
                    "that P is exactly symmetric after 2,000 steps."
                ),
                "key_points": [
                    "A = f(A) element-wise can read already-overwritten elements.",
                    "Products are safe: Eigen uses a temporary for them.",
                    "Evaluate into a separate matrix, or use .eval().",
                ],
            },
            {
                "heading": "Storage order, alignment, quaternion order",
                "body": (
                    "Eigen stores matrices column by column by default.  The wire format lists R_star "
                    "and the inertia row by row.  Copying the 9 doubles in memory order would transpose "
                    "them, which for an asymmetric matrix is a silent error, so the code copies element "
                    "by element with (row, column) indices, which do not depend on storage order.\n\n"
                    "Some fixed-size types (Vector4d, Matrix4d, 6×6) are vectorized with SIMD "
                    "instructions that need 16-byte alignment.  Since C++17 `new` respects alignment, "
                    "but passing these types by value can still be misaligned on some platforms: pass "
                    "them by const reference.\n\n"
                    "Eigen::Quaterniond's constructor takes (w, x, y, z), but it stores and returns "
                    "(x, y, z, w).  This project keeps quaternions as plain Vector4d in the wire order "
                    "[x y z w] to avoid mixing the two."
                ),
                "key_points": [
                    "Eigen is column-major; the wire is row-major: copy by (row, col).",
                    "Pass vectorized Eigen types by const reference.",
                    "Quaterniond(w, x, y, z) but coeffs() = (x, y, z, w).",
                ],
            },
            {
                "heading": "Solve, do not invert",
                "body": (
                    "The Kalman gain is K = P Hᵀ S⁻¹.  Forming S⁻¹ and multiplying loses accuracy when "
                    "S is badly conditioned, and costs more.  mekf.cpp factors S once (LU, "
                    "PartialPivLU) and uses the factorization twice: for the gain and for the "
                    "normalized innovation rᵀS⁻¹r.  Python's np.linalg.solve uses the same LU method, "
                    "which is one reason the two implementations agree to 1e-14.\n\n"
                    "The exception is a 3×3 matrix that must be inverted, such as the QUEST covariance: "
                    "Eigen's fixed 3×3 .inverse() uses the closed-form cofactor formula."
                ),
                "key_points": [
                    "x = A⁻¹b: factor A and solve; do not form A⁻¹.",
                    "Reuse one factorization for every solve with the same matrix.",
                    "Same algorithm in both languages → closer agreement.",
                ],
            },
        ],
        "worked_example": (
            "The aliasing error, step by step, on a 2×2 matrix\n\n"
            "  P = [1 2]      wanted ½(P + Pᵀ) = [1 3]\n"
            "      [4 3]                          [3 3]\n\n"
            "In place, in Eigen's column-major order:\n"
            "  P(0,0) = ½(1 + 1) = 1\n"
            "  P(1,0) = ½(4 + 2) = 3        ← P(1,0) is now 3\n"
            "  P(0,1) = ½(2 + P(1,0)) = ½(2 + 3) = 2.5   ← reads the new value\n"
            "  P(1,1) = 3\n"
            "Result [1 2.5; 3 3]: not symmetric.  Through a temporary: [1 3; 3 3]."
        ),
    },

    "cpp_build_and_test": {
        "title": "Building and Testing Flight Software: CMake, GoogleTest, Back-to-Back",
        "icon": "🧪",
        "sections": [
            {
                "heading": "CMake",
                "body": (
                    "CMake describes a build; Ninja or make runs it.  fsw_cpp/CMakeLists.txt defines "
                    "targets: the library (estimators, control laws, math), the process, and the test "
                    "program.  Each target has its own sources and flags.  PUBLIC settings pass to "
                    "anything that links the target, PRIVATE ones do not: the library's include folder "
                    "is PUBLIC, its flight flags (-fno-exceptions) PRIVATE.\n\n"
                    "Dependencies are downloaded at configure time (FetchContent) and pinned by SHA-256 "
                    "hash, so a changed archive fails the build instead of changing the code.  The "
                    "build runs in Linux (WSL on Windows):\n"
                    "  python -m spacecraft_ngc.fsw.cpp build      (or: test, bench)"
                ),
                "key_points": [
                    "Targets with their own sources and flags; PUBLIC vs PRIVATE.",
                    "Pin downloaded dependencies by hash.",
                    "One command builds and tests: python -m spacecraft_ngc.fsw.cpp test.",
                ],
            },
            {
                "heading": "Same numbers on every machine",
                "body": (
                    "Floating-point results depend on the order of operations.  A fused multiply-add "
                    "(FMA) computes a·b + c with one rounding instead of two.  ARM processors, such as "
                    "the Raspberry Pi's, use FMA by default; a default x86-64 build does not.  So the "
                    "same source can give different last bits on the two.  -ffp-contract=off forbids "
                    "fusing, which keeps them identical.\n\n"
                    "-ffast-math would allow the compiler to reorder sums and assume no NaN: faster, "
                    "and no longer reproducible.  Flight code does not use it."
                ),
                "key_points": [
                    "FMA changes rounding: off for reproducible results.",
                    "Never -ffast-math in code that must match a reference.",
                    "Reproducible builds make back-to-back comparisons meaningful.",
                ],
            },
            {
                "heading": "Unit tests and the back-to-back gate",
                "body": (
                    "GoogleTest unit tests (fsw_cpp/tests/) check the physics each part is built on: "
                    "QUEST and TRIAD recover a known attitude, an axial dipole has the closed-form "
                    "field, one vector cannot correct rotation about itself, B-dot opposes ḃ, the "
                    "flight software allocates nothing after init.\n\n"
                    "The gate for the port is the back-to-back test (fsw/back_to_back.py).  A Python "
                    "run records every SensorFrame and GroundCommand; the same inputs are replayed into "
                    "the C++ process; every output is compared step by step.  Replay, not two "
                    "closed-loop runs: in closed loop a last-bit difference changes the next command, "
                    "then the dynamics, then every later sensor reading, and a bug cannot be told from "
                    "rounding.\n\n"
                    "Measured over 9 estimator/law pairings, 15,300 steps when the port was new "
                    "(Phase 3): worst relative difference 8e-14, every knowledge source identical "
                    "(SIM-004, tolerance 1e-9).  The gate grows with the software: by Phase 5 it is 20 "
                    "cases and 31,500 steps (modes, PID and LQR, an uploaded calibration), worst "
                    "1.7e-12.  A comparison "
                    "that cannot fail proves nothing, so a test gives the C++ a B-dot gain wrong by one "
                    "part in a million and checks the gate fails."
                ),
                "key_points": [
                    "Unit tests check physical properties, not lines of code.",
                    "Back-to-back: replay the same inputs, compare every output.",
                    "Inject a known fault to prove the comparison can fail.",
                ],
            },
        ],
        "worked_example": (
            "Where the time goes in one SIL step (measured, x86-64)\n\n"
            "  C++ flight-software step (MEKF with star, Sun and field updates,\n"
            "    IGRF degree 8, wheel PD law)                          4.0 µs\n"
            "  Same step through the pipe to the WSL process         420 µs\n"
            "  Python flight-software step                           590 µs\n"
            "  Whole simulation step (dynamics, sensors, logging)  ~5,400 µs\n\n"
            "The pipe and WSL are 99% of the C++ round trip, and the round trip is under 10% of "
            "a simulation step, so SIL runs take about as long as Python runs.  The 4 µs is the "
            "number that matters for flight: ADCS-010 allows 10 ms per step on the flight "
            "processor, 2,500 times more."
        ),
    },
}
