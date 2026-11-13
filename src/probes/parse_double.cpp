// parse-double: how does each text-to-double route round "2.4" (and friends) on this system?
// Pinocchio's MJCF parser reads numbers through boost::property_tree, i.e. std::istringstream >> double.
#include <boost/lexical_cast.hpp>
#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <string>

int main()
{
    const char *texts[] = {"2.4", "1.3", "0.4", "0.1", "1e-3", "3.14159265358979", "123.456"};
    int bad = 0;
    for (const char *s : texts) {
        double ref = std::strtod(s, nullptr);
        double ss; std::istringstream(s) >> ss;
        double lc = boost::lexical_cast<double>(s);
        long double ld = std::strtold(s, nullptr);
        double via_ld = (double)ld;
        std::printf("%-18s strtod %.17g | istringstream %.17g%s | lexical_cast %.17g%s | (double)strtold %.17g%s\n", s,
                    ref, ss, ss == ref ? "" : " DIFF", lc, lc == ref ? "" : " DIFF", via_ld, via_ld == ref ? "" : " DIFF");
        bad += (ss != ref) + (lc != ref);
    }
    std::printf("PARSE-DOUBLE %s (%d mismatches vs strtod)\n", bad ? "MISMATCH" : "OK", bad);
    return 0;
}
