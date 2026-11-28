#include "xpi_realtime/quadrature.hpp"

#include <stdexcept>

namespace xpi_realtime
{

namespace
{
// Forward rotation (A leads B): states (A,B) 00 -> 10 -> 11 -> 01 -> 00,
// as codes (A << 1) | B: 0 -> 2 -> 3 -> 1 -> 0.
constexpr int kForwardNext[4] = {2, 0, 3, 1};

// +1 forward, -1 backward, 0 no change, 2 invalid (both channels changed)
constexpr int delta_x4(int from, int to)
{
  if (from == to) {
    return 0;
  }
  if (kForwardNext[from] == to) {
    return 1;
  }
  if (kForwardNext[to] == from) {
    return -1;
  }
  return 2;
}
}  // namespace

QuadratureDecoder::QuadratureDecoder(int mode)
: mode_(mode)
{
  if (mode != 1 && mode != 2 && mode != 4) {
    throw std::invalid_argument("quadrature mode must be 1, 2 or 4");
  }
}

void QuadratureDecoder::reset(bool a, bool b)
{
  state_ = (a ? 2 : 0) | (b ? 1 : 0);
}

int QuadratureDecoder::update(bool a, bool b)
{
  const int next = (a ? 2 : 0) | (b ? 1 : 0);
  const int d = delta_x4(state_, next);
  const bool a_changed = ((state_ ^ next) & 2) != 0;
  const bool a_rose = a_changed && a;
  state_ = next;

  if (d == 2) {
    ++errors_;
    return 0;
  }
  int step = 0;
  if (mode_ == 4) {
    step = d;
  } else if (mode_ == 2) {
    step = a_changed ? d : 0;
  } else {
    step = a_rose ? d : 0;
  }
  count_ += step;
  return step;
}

}  // namespace xpi_realtime
