#include <gtest/gtest.h>

#include <stdexcept>

#include "xpi_realtime/quadrature.hpp"

using xpi_realtime::QuadratureDecoder;

namespace
{
// One forward cycle, A leading B: (A,B) = 10, 11, 01, 00
const bool kForward[4][2] = {{true, false}, {true, true}, {false, true}, {false, false}};

void run(QuadratureDecoder & d, int cycles, bool forward)
{
  for (int c = 0; c < cycles; ++c) {
    for (int i = 0; i < 4; ++i) {
      const int k = forward ? i : (2 - i + 4) % 4;  // backward: 01, 11, 10, 00
      d.update(kForward[k][0], kForward[k][1]);
    }
  }
}
}  // namespace

TEST(Quadrature, X4CountsEveryEdge)
{
  QuadratureDecoder d(4);
  d.reset(false, false);
  run(d, 10, true);
  EXPECT_EQ(d.count(), 40);
  run(d, 3, false);
  EXPECT_EQ(d.count(), 28);
  EXPECT_EQ(d.errors(), 0u);
}

TEST(Quadrature, X2AndX1)
{
  QuadratureDecoder x2(2), x1(1);
  x2.reset(false, false);
  x1.reset(false, false);
  run(x2, 10, true);
  run(x1, 10, true);
  EXPECT_EQ(x2.count(), 20);
  EXPECT_EQ(x1.count(), 10);
  run(x2, 10, false);
  run(x1, 10, false);
  EXPECT_EQ(x2.count(), 0);
  EXPECT_EQ(x1.count(), 0);
}

TEST(Quadrature, MatchesFormerPythonDirection)
{
  // The Python node counted +1 when A rose while B was low.
  QuadratureDecoder d(1);
  d.reset(false, false);
  EXPECT_EQ(d.update(true, false), 1);
}

TEST(Quadrature, MissedEdgeIsAnErrorNotMotion)
{
  QuadratureDecoder d(4);
  d.reset(false, false);
  EXPECT_EQ(d.update(true, true), 0);  // both changed: one edge was lost
  EXPECT_EQ(d.errors(), 1u);
  EXPECT_EQ(d.count(), 0);
  EXPECT_EQ(d.update(false, true), 1);  // and decoding goes on from the new state
}

TEST(Quadrature, Jitter)
{
  // Contact bounce on one channel cancels out.
  QuadratureDecoder d(4);
  d.reset(false, false);
  for (int i = 0; i < 5; ++i) {
    d.update(true, false);
    d.update(false, false);
  }
  EXPECT_EQ(d.count(), 0);
  EXPECT_EQ(d.errors(), 0u);
}

TEST(Quadrature, RejectsBadMode)
{
  EXPECT_THROW(QuadratureDecoder(3), std::invalid_argument);
}
