// Quadrature decoding for incremental encoders (channels A and B).
//
// The decoder is fed the level of both channels after every edge, in the order the
// edges happened. In X4 mode every edge counts, X2 counts the edges of A only and X1
// the rising edges of A only. A transition where both channels changed at once means
// an edge was missed (the encoder outran the reader or there is noise): it is counted
// as an error and not as motion, since its direction is unknown.
#pragma once

#include <cstdint>

namespace xpi_realtime
{

class QuadratureDecoder
{
public:
  // mode: 1, 2 or 4 counts per quadrature cycle
  explicit QuadratureDecoder(int mode = 4);

  // Current levels, e.g. read once when the lines are requested.
  void reset(bool a, bool b);

  // Levels after an edge. Returns the count change (-1, 0 or +1).
  int update(bool a, bool b);

  int64_t count() const {return count_;}
  uint64_t errors() const {return errors_;}
  int mode() const {return mode_;}

private:
  int mode_;
  int state_ = 0;      // (A << 1) | B
  int64_t count_ = 0;
  uint64_t errors_ = 0;
};

}  // namespace xpi_realtime
