// Built and run on Linux (host): g++ -O2 -std=gnu++17 -I<pin include> -I<eigen include> eig_seeds.cpp
// Same checks as Pinocchio's unittest/eigenvalues.cpp test_random_matrix, repeated for many seeds.
#include <pinocchio/math/eigenvalues.hpp>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cstdio>
#include <cstdlib>
using namespace pinocchio;
int main() {
  int seeds_failing = 0;
  for (unsigned seed = 1; seed <= 200; seed++) {
    std::srand(seed);
    int fails = 0;
    for (int k = 0; k < 1000; ++k) {
      const Eigen::MatrixXd A = Eigen::MatrixXd::Random(10, 10);
      const Eigen::MatrixXd M = A * A.transpose();
      Eigen::EigenSolver<Eigen::MatrixXd> es(M, true);
      Eigen::VectorXd ev = es.eigenvalues().real();
      std::sort(ev.data(), ev.data() + ev.size());
      const double ref = ev[ev.size() - 1];
      auto v = computeLargestEigenvector(M, 10);
      auto l = retrieveLargestEigenvalue(v);
      bool ok = std::fabs(l - ref) / (std::max)(l, ref) <= 1e-2 && (M * v).isApprox(l * v, 1e-2);
      if (!ok) {
        auto vf = computeLargestEigenvector(M, 1000);
        auto lf = retrieveLargestEigenvalue(vf);
        ok = std::fabs(lf - ref) / (std::max)(lf, ref) <= 1e-2 && (M * vf).isApprox(lf * vf, 1e-2);
      }
      fails += !ok;
    }
    if (fails) { seeds_failing++; if (seeds_failing <= 5) std::printf("seed %u: %d of 1000 matrices fail\n", seed, fails); }
  }
  std::printf("LINUX: %d of 200 seeds have at least one failing matrix\n", seeds_failing);
}
