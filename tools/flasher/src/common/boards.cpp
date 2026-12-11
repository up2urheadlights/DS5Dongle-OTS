// The board an EXE is built for is chosen by name (FLASHER_BOARD in CMake);
// every back end is compiled into every EXE, so the tests cover them all.
#include "board.h"

namespace flasher {

std::unique_ptr<Board> make_board(const std::string& id) {
    if (id == "haute") return make_haute_board();
    if (id == "alef") return make_alef_board();
    return nullptr;
}

}  // namespace flasher
