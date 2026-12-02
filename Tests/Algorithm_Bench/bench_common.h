#pragma once

#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace bench {
using Clock = std::chrono::steady_clock;

inline std::string quote(const std::string &value)
{
    std::ostringstream out;
    out << '"';
    for (unsigned char c : value) {
        if (c == '"' || c == '\\') out << '\\' << c;
        else if (c < 32) out << "\\u" << std::hex << std::setfill('0') << std::setw(4) << int(c);
        else out << c;
    }
    out << '"';
    return out.str();
}

inline std::string number(double value)
{
    if (!std::isfinite(value)) throw std::domain_error("nonfinite measurement");
    std::ostringstream out;
    out << std::setprecision(17) << value;
    return out.str();
}

inline std::string array(const std::vector<std::string> &entries)
{
    std::string result = "[";
    for (const auto &entry : entries) {
        if (result.size() > 1) result += ',';
        result += entry;
    }
    return result + ']';
}

class Suite {
public:
    explicit Suite(std::string name) : name_(name) {}

    template <typename Test>
    void run(const std::string &module, const std::string &name, Test test)
    {
        module_ = module;
        case_ = name;
        checks_ = 0;
        std::string status, error;
        try {
            test();
            if (!checks_) throw std::logic_error("case has no assertions");
            status = "passed";
        } catch (const std::exception &e) {
            status = "failed";
            error = e.what();
            failures_++;
            std::cerr << "FAIL " << module << "." << name << " " << error << '\n';
        }
        cases_.push_back("{" + context() + ",\"status\":" + quote(status) +
                         ",\"assertions\":" + std::to_string(checks_) +
                         ",\"error\":" + quote(error) + "}");
    }

    void check(bool ok, const std::string &description)
    {
        checks_++;
        if (!ok) throw std::runtime_error(description);
    }

    // Keep the reproduction details and fail the case when a known defect returns.
    void expect(bool ok, const std::string &id, const std::string &source,
                const std::string &input, const std::string &expected, const std::string &observed)
    {
        checks_++;
        if (ok) return;
        findings_.push_back("{" + context() + ",\"id\":" + quote(id) +
            ",\"source\":" + quote(source) + ",\"input\":" + quote(input) +
            ",\"expected\":" + quote(expected) + ",\"observed\":" + quote(observed) + "}");
        throw std::runtime_error(id + " (" + source + ") " + observed);
    }

    void metric(const std::string &name, double value, const std::string &unit)
    {
        metrics_.push_back("{" + context() + ",\"name\":" + quote(name) +
                           ",\"value\":" + number(value) + ",\"unit\":" + quote(unit) + "}");
    }

    template <typename Step>
    void timing(const std::string &module, const std::string &operation, int iterations, Step step)
    {
        if (iterations <= 0) throw std::logic_error("invalid timing sample count");
        double checksum = 0.0;
        const auto start = Clock::now();
        for (int i = 0; i < iterations; ++i) checksum += step(i);
        const double elapsed = std::chrono::duration<double, std::micro>(Clock::now() - start).count();
        timings_.push_back("{\"module\":" + quote(module) + ",\"operation\":" + quote(operation) +
            ",\"iterations\":" + std::to_string(iterations) + ",\"mean_step_us\":" +
            number(elapsed / iterations) + ",\"checksum\":" + number(checksum) + "}");
    }

    int finish(int argc, char **argv) const
    {
        if (argc > 2) return 2;
        const std::string report = "{\"name\":" + quote(name_) + ",\"cases\":" + array(cases_) +
            ",\"metrics\":" + array(metrics_) + ",\"timings\":" + array(timings_) +
            ",\"discovered_findings\":" + array(findings_) + "}\n";
        if (argc == 2) {
            std::ofstream out(argv[1]);
            out << report;
            out.close();
            if (!out) return 2;
        } else std::cout << report;
        return failures_ ? 1 : 0;
    }

private:
    std::string context() const { return "\"module\":" + quote(module_) + ",\"case\":" + quote(case_); }
    std::string name_, module_, case_;
    std::vector<std::string> cases_, findings_, metrics_, timings_;
    int failures_ = 0, checks_ = 0;
};
} // namespace bench
