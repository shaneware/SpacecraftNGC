"""Quiz questions for the Phase 3 topics: C++ for flight software (merged into QUIZZES)."""

CPP_QUIZZES: dict[str, list[dict]] = {
    "cpp_flight_rules": [
        {
            "text": "Why does flight software avoid heap allocation after initialization?",
            "options": [
                "A) The heap is slower to read than the stack",
                "B) An allocation can fail or take an unbounded time on a fragmented heap",
                "C) C++ does not support a heap on embedded processors",
                "D) Heap memory cannot hold doubles",
            ],
            "answer": 1,
            "explanation": ("Allocation at run time can fail, and its duration depends on the heap's state, so a "
                            "step's worst-case time cannot be bounded.  Fixed-size types and static storage "
                            "remove the question; tests/test_fsw.cpp counts allocations to prove it."),
            "difficulty": "beginner",
        },
        {
            "text": ("A parameter table arrives with the control-law byte set to 200, but the enum has 6 values.  "
                     "What does `static_cast<ControlLawKind>(200)` do?"),
            "options": [
                "A) Throws an exception",
                "B) Rounds to the nearest valid value",
                "C) Produces an enum holding 200 with no error; the code must range-check it",
                "D) Fails to compile",
            ],
            "answer": 2,
            "explanation": ("static_cast does not validate.  Fsw::init checks every enum against its last value "
                            "and returns InitStatus::BAD_ENUM, so a corrupted byte is rejected at the boundary."),
            "difficulty": "intermediate",
        },
        {
            "text": "FswParams is 4,712 bytes in memory but 4,646 bytes on the wire.  Why?",
            "options": [
                "A) The wire format compresses doubles",
                "B) The compiler pads the struct so each double is 8-byte aligned; the wire has no gaps",
                "C) Bools take 8 bytes in memory",
                "D) The C++ struct stores a checksum",
            ],
            "answer": 1,
            "explanation": ("Struct layout includes padding for alignment, and it can differ between compilers.  "
                            "Packing field by field gives a layout the ICD defines, the same in every language."),
            "difficulty": "intermediate",
        },
    ],
    "cpp_types": [
        {
            "text": "In C++, `std::size_t n = 1; auto k = n - 2;` gives k = ?",
            "options": [
                "A) -1",
                "B) 0",
                "C) 18,446,744,073,709,551,615 (unsigned wrap-around)",
                "D) A compile error",
            ],
            "answer": 2,
            "explanation": ("Unsigned arithmetic is modulo 2⁶⁴.  Indices like P[n − 2] are safe only where the "
                            "code guarantees n ≥ 2, as the IGRF recursion does by starting at n = 2."),
            "difficulty": "beginner",
        },
        {
            "text": "A function returns a std::span over a std::array declared inside it.  What happens when the caller reads it?",
            "options": [
                "A) The span keeps the array alive",
                "B) The array is copied into the span",
                "C) The array no longer exists; the read gives undefined behaviour",
                "D) The compiler moves the array to the heap",
            ],
            "answer": 2,
            "explanation": ("A span is a pointer and a length: it does not own data.  The local array is destroyed "
                            "when the function returns, and the span then points at dead memory."),
            "difficulty": "intermediate",
        },
        {
            "text": "What does RAII guarantee?",
            "options": [
                "A) Objects are allocated on the heap",
                "B) A resource is released by the owning object's destructor on every path out of its scope",
                "C) Exceptions are never thrown",
                "D) Variables are initialized to zero",
            ],
            "answer": 1,
            "explanation": ("The constructor acquires, the destructor releases, and destructors run on every exit "
                            "path, normal or not.  std::unique_ptr, std::fstream and std::lock_guard work this way."),
            "difficulty": "beginner",
        },
    ],
    "cpp_eigen": [
        {
            "text": "What is wrong with `P = 0.5 * (P + P.transpose());` in Eigen?",
            "options": [
                "A) Nothing: Eigen always uses a temporary",
                "B) It aliases: elements are overwritten before their transposed partners are read",
                "C) transpose() allocates memory",
                "D) It only works for square matrices",
            ],
            "answer": 1,
            "explanation": ("Element-wise expressions are evaluated in place.  Evaluate into a new matrix first "
                            "(as symmetrize() in mekf.cpp does) or call .eval().  Products are the exception."),
            "difficulty": "intermediate",
        },
        {
            "text": "Why does mekf.cpp write `const Mat6 P_new = Phi * P_ * Phi.transpose() + Q;` instead of `auto P_new = ...`?",
            "options": [
                "A) auto is not allowed in C++20",
                "B) With auto, P_new is an unevaluated expression that still refers to P_",
                "C) Mat6 is faster to type",
                "D) auto would make P_new an integer",
            ],
            "answer": 1,
            "explanation": ("Eigen expressions are evaluated on assignment to a matrix type.  An auto variable "
                            "keeps the expression, so if P_ changes before P_new is read, P_new changes too."),
            "difficulty": "advanced",
        },
        {
            "text": "The wire lists a 3×3 matrix row by row.  Eigen::Matrix3d is column-major.  Copying the 9 doubles in memory order gives:",
            "options": [
                "A) The same matrix",
                "B) The transpose",
                "C) A compile error",
                "D) A matrix of zeros",
            ],
            "answer": 1,
            "explanation": ("Row-major data read as column-major is the transpose: silent for a symmetric matrix, "
                            "wrong for an asymmetric one.  Copy by (row, column) indices, which do not depend on "
                            "storage order."),
            "difficulty": "intermediate",
        },
    ],
    "cpp_build_and_test": [
        {
            "text": "Why does the back-to-back test replay recorded inputs instead of comparing two closed-loop runs?",
            "options": [
                "A) Replay is faster",
                "B) In closed loop a last-bit difference feeds back through the dynamics, so a bug cannot be told from rounding",
                "C) The C++ cannot run in closed loop",
                "D) Closed-loop runs use different random seeds",
            ],
            "answer": 1,
            "explanation": ("Replay gives both implementations identical inputs at every step, so any difference "
                            "is the flight software's own.  Measured: 8e-14 worst, against a 1e-9 tolerance."),
            "difficulty": "intermediate",
        },
        {
            "text": "Why is fsw_cpp built with -ffp-contract=off?",
            "options": [
                "A) It makes the code faster",
                "B) Fused multiply-add rounds differently, and ARM uses it by default where x86-64 does not",
                "C) GoogleTest requires it",
                "D) It turns off floating point",
            ],
            "answer": 1,
            "explanation": ("An FMA computes a·b + c with one rounding.  Allowing it would make the Raspberry Pi's "
                            "results differ from the x86 build's in the last bits; forbidding it keeps them equal."),
            "difficulty": "advanced",
        },
        {
            "text": "A test checks that the C++ fails the back-to-back gate when its B-dot gain is off by 1e-6.  Why?",
            "options": [
                "A) To measure the C++ speed",
                "B) To prove the comparison can fail: a gate that always passes proves nothing",
                "C) To tune the B-dot gain",
                "D) Because 1e-6 is the flight tolerance",
            ],
            "answer": 1,
            "explanation": ("Injecting a known fault shows the comparison is wired to the real outputs and its "
                            "tolerance is tight enough to see a small error."),
            "difficulty": "beginner",
        },
    ],
}
