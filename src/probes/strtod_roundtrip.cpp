// strtod-check: parse every string in a reference file with strtod (and
// std::istringstream, which Pinocchio's XML/MJCF parsers and Boost's text archives
// use) and compare with the correctly rounded value recorded on Linux by
// tools/strtod_ref.py (Python's float() is correctly rounded).
//   pin-probe-strtod strtod-ref.txt        lines: "<kind> <text> <expected bits in hex>"
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <sstream>
#include <string>

int main(int argc, char **argv)
{
    FILE *f = std::fopen(argc > 1 ? argv[1] : "strtod-ref.txt", "r");
    if (!f) { std::perror("open"); return 1; }
    char kind[32], text[96];
    unsigned long long want;
    struct Count { long n = 0, bad_strtod = 0, bad_stream = 0; long long worst = 0; };
    std::map<std::string, Count> per;
    int shown = 0;
    while (std::fscanf(f, "%31s %95s %llx", kind, text, &want) == 3) {
        double a = std::strtod(text, nullptr), b = 0;
        std::istringstream(text) >> b;
        uint64_t ga, gb; std::memcpy(&ga, &a, 8); std::memcpy(&gb, &b, 8);
        Count &c = per[kind];
        c.n++;
        if (ga != want) {
            long long d = llabs((long long)(ga - want));
            if (d > c.worst) c.worst = d;
            c.bad_strtod++;
            if (shown++ < 6) {
                double w; uint64_t ww = want; std::memcpy(&w, &ww, 8);
                std::printf("EX %-8s %-26s strtod %.17g  correct %.17g  (%lld ulp)\n", kind, text, a, w, d);
            }
        }
        if (gb != want) c.bad_stream++;
    }
    long tot = 0, bad = 0;
    for (auto &kv : per) {
        std::printf("STRTOD %-8s %7ld strings: strtod wrong %6ld (%.3f%%), istringstream wrong %6ld, worst %lld ulp\n",
                    kv.first.c_str(), kv.second.n, kv.second.bad_strtod, 100.0 * kv.second.bad_strtod / kv.second.n,
                    kv.second.bad_stream, kv.second.worst);
        tot += kv.second.n; bad += kv.second.bad_strtod;
    }
    std::printf("STRTOD-CHECK %ld strings, %ld not correctly rounded (%.3f%%)\n", tot, bad, 100.0 * bad / tot);
    return 0;
}
