// ICRA 2019: articulated kinematics and adaptively homotopic warm starting.
// Original case 1, four bodies, 80 nodes, h = tf / 80.
#include <algorithm>
#include <array>
#include <casadi/casadi.hpp>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
using casadi::DM;
using casadi::SX;
constexpr int N = 80, B = 4, Q = 10;
using Point = std::array<double, 2>;
using Polygon = std::array<Point, 4>;
using SPoint = std::array<SX, 2>;
using SPolygon = std::array<SPoint, 4>;
const std::array<Polygon, 2> obstacles = {
    Polygon{{{-20, -15}, {-10, -15}, {-5, 0}, {-20, 5}}},
    Polygon{{{0, -20}, {20, -20}, {20, -2}, {-2, -2}}}};
double area(const Polygon &p) {
  double value = 0;
  for (int i = 0; i < 4; ++i)
    value += p[i][0] * p[(i + 1) % 4][1] - p[i][1] * p[(i + 1) % 4][0];
  return std::abs(value) * .5;
}
Point center(const Polygon &p) {
  Point c{};
  for (auto v : p) {
    c[0] += v[0] / 4;
    c[1] += v[1] / 4;
  }
  return c;
}
SX triangle_sum(const SPoint &p, const SPolygon &poly) {
  SX a = 0;
  for (int j = 0; j < 4; ++j) {
    int k = (j + 1) % 4;
    a += .5 * fabs((poly[j][0] - p[0]) * (poly[k][1] - p[1]) -
                   (poly[j][1] - p[1]) * (poly[k][0] - p[0]));
  }
  return a;
}
SPolygon rectangle(const SX &x, const SX &y, const SX &theta, int body) {
  SPolygon r;
  double front = body ? 1 : 1.75, rear = body ? 1 : .25;
  double dx[] = {front, front, -rear, -rear}, dy[] = {1, -1, -1, 1};
  for (int k = 0; k < 4; ++k)
    r[k] = {x + dx[k] * cos(theta) - dy[k] * sin(theta),
            y + dx[k] * sin(theta) + dy[k] * cos(theta)};
  return r;
}

struct Model {
  casadi::Function solver, values;
  std::vector<double> lower, upper, gl, gu;
  Model(int stage, const std::string &linear_solver) {
    SX z = SX::sym("z", N * Q + 1), gamma = SX::sym("gamma"), tf = z(N * Q),
       h = tf / N, cost = stage == 0 ? SX(0) : tf;
    auto q = [&](int i, int j) { return z(i * Q + j); };
    std::vector<SX> g;
    auto add = [&](const SX &expr, double low = 0, double high = 0) {
      g.push_back(expr);
      gl.push_back(low);
      gu.push_back(high);
    };
    lower.assign(N * Q + 1, -1e20);
    upper.assign(N * Q + 1, 1e20);
    lower.back() = 1;
    upper.back() = 40;
    for (int i = 0; i < N; ++i) {
      for (int j = 6; j < 10; ++j) {
        double bound = j == 6 ? 2. : j == 7 ? .25 : j == 8 ? .7 : .5;
        if (stage == 0 && (j == 7 || j == 9))
          bound = 1e20;
        lower[i * Q + j] = -bound;
        upper[i * Q + j] = bound;
      }
      if (i) {
        add(q(i, 0) - q(i - 1, 0) - h * q(i - 1, 6) * cos(q(i - 1, 2)));
        add(q(i, 1) - q(i - 1, 1) - h * q(i - 1, 6) * sin(q(i - 1, 2)));
        add(q(i, 2) - q(i - 1, 2) - h * q(i - 1, 6) * tan(q(i - 1, 8)) / 1.5);
        add(q(i, 6) - q(i - 1, 6) - h * q(i - 1, 7));
        add(q(i, 8) - q(i - 1, 8) - h * q(i - 1, 9));
        SX speed = q(i - 1, 6);
        for (int b = 1; b < B; ++b) {
          add(q(i, 2 + b) - q(i - 1, 2 + b) -
              h * speed * sin(q(i - 1, 1 + b) - q(i - 1, 2 + b)) / 3);
          speed *= cos(q(i - 1, 1 + b) - q(i - 1, 2 + b));
        }
      }
      SX x = q(i, 0), y = q(i, 1);
      for (int b = 0; b < B; ++b) {
        if (b) {
          x -= 3 * cos(q(i, 2 + b));
          y -= 3 * sin(q(i, 2 + b));
          if (stage > 0)
            add(q(i, 1 + b) - q(i, 2 + b), -1.57, 1.57);
        }
        auto body = rectangle(x, y, q(i, 2 + b), b);
        if (i == N - 1 && stage > 0)
          for (auto vertex : body) {
            add(vertex[0], 4, 20);
            add(vertex[1], -1.3, 1.3);
          }
        if (stage == 2) {
          for (auto polygon : obstacles) {
            Point c = center(polygon);
            cost += exp(-((x - c[0]) * (x - c[0]) + (y - c[1]) * (y - c[1])));
            SPolygon shrunk;
            for (int k = 0; k < 4; ++k)
              shrunk[k] = {c[0] + gamma * (polygon[k][0] - c[0]),
                           c[1] + gamma * (polygon[k][1] - c[1])};
            for (int k = 0; k < 4; ++k) {
              add(triangle_sum(shrunk[k], body), 4.1, 1e20);
              add(triangle_sum(body[k], shrunk) - area(polygon) * gamma * gamma,
                  .1, 1e20);
            }
          }
        }
      }
    }
    lower[0] = upper[0] = -10;
    lower[1] = upper[1] = -17;
    for (int j = 2; j < 6; ++j)
      lower[j] = upper[j] = 0;
    if (stage == 0)
      cost =
          (q(N - 1, 0) - 12) * (q(N - 1, 0) - 12) + q(N - 1, 1) * q(N - 1, 1);
    else {
      for (int j = 6; j < 10; ++j)
        lower[j] = upper[j] = 0;
      for (int j : {6, 7, 9})
        lower[(N - 1) * Q + j] = upper[(N - 1) * Q + j] = 0;
    }
    casadi::Dict options;
    options["print_time"] = false;
    options["ipopt.print_level"] = 0;
    options["ipopt.sb"] = "yes";
    options["ipopt.tol"] = 1e-6;
    options["ipopt.constr_viol_tol"] = 1e-7;
    options["ipopt.max_iter"] = 5000;
    options["ipopt.max_cpu_time"] = 120.;
    options["ipopt.mu_strategy"] = "adaptive";
    options["ipopt.bound_push"] = .0001;
    options["ipopt.linear_solver"] = linear_solver;
    if (const char *hsl = std::getenv("HSL_LIBRARY"))
      options["ipopt.hsllib"] = hsl;
    SX constraints = SX::vertcat(g);
    solver = casadi::nlpsol(
        "stage" + std::to_string(stage), "ipopt",
        casadi::SXDict{{"x", z}, {"p", gamma}, {"f", cost}, {"g", constraints}},
        options);
    values = casadi::Function("validate" + std::to_string(stage), {z, gamma},
                              {constraints});
  }
  bool solve(std::vector<double> &previous, double gamma) {
    auto answer = solver(casadi::DMDict{{"x0", previous},
                                        {"p", gamma},
                                        {"lbx", lower},
                                        {"ubx", upper},
                                        {"lbg", gl},
                                        {"ubg", gu}});
    if (!bool(solver.stats().at("success"))) {
      std::cout << "  solve status: "
                << solver.stats().at("return_status").to_string() << std::endl;
      return false;
    }
    auto trial = answer.at("x").nonzeros();
    if (violation(trial, gamma) > 2e-5)
      return false;
    previous = trial;
    return true;
  }
  double violation(const std::vector<double> &z, double gamma) {
    auto g = values(std::vector<DM>{DM(z), DM(gamma)})[0].nonzeros();
    double value = 0;
    for (size_t i = 0; i < g.size(); ++i)
      value = std::max({value, gl[i] - g[i], g[i] - gu[i]});
    for (size_t i = 0; i < z.size(); ++i) {
      if (!std::isfinite(z[i]))
        return 1e100;
      value = std::max({value, lower[i] - z[i], z[i] - upper[i]});
    }
    return value;
  }
};

std::vector<double> initialize() {
  std::vector<double> z(N * Q + 1, 0);
  z.back() = 35;
  for (int i = 0; i < N; ++i) {
    double s = double(i) / (N - 1);
    z[i * Q] = -10 + 27 * s;
    z[i * Q + 1] = -17 + 17 * (3 * s * s - 2 * s * s * s);
    double theta = std::atan(17 * (6 * s - 6 * s * s) / 27);
    for (int b = 0; b < 4; ++b)
      z[i * Q + 2 + b] = theta;
    z[i * Q + 6] = i == 0 || i == N - 1 ? 0 : 1.5;
  }
  return z;
}

int main(int argc, char **argv) {
  try {
    std::filesystem::path output = "results";
    std::string linear_solver = "mumps";
    for (int i = 1; i < argc; ++i) {
      std::string arg = argv[i];
      if (arg == "--output" && i + 1 < argc)
        output = std::filesystem::u8path(argv[++i]);
      else if (arg == "--linear-solver" && i + 1 < argc)
        linear_solver = argv[++i];
      else
        throw std::runtime_error("Usage: tractor_trailer_demo [--output DIR] "
                                 "[--linear-solver mumps]");
    }
    auto begin = std::chrono::steady_clock::now();
    auto solution = initialize();
    std::cout << "Endpoint warm start" << std::endl;
    Model relaxed(0, linear_solver);
    if (!relaxed.solve(solution, .05))
      throw std::runtime_error("Endpoint warm start failed");
    std::cout << "Articulated terminal-box warm start" << std::endl;
    Model free_space(1, linear_solver);
    if (!free_space.solve(solution, .05))
      throw std::runtime_error("Terminal-box warm start failed");
    std::cout << "Initial homotopy subproblem, gamma=0.05" << std::endl;
    Model nominal(2, linear_solver);
    if (!nominal.solve(solution, .05))
      throw std::runtime_error("Initial homotopy subproblem failed");
    double gamma = .05, step = .2;
    int consecutive = 0;
    std::vector<std::array<double, 4>> history{{0, gamma, step, 1}};
    for (int iteration = 1; gamma < 1; ++iteration) {
      double trial = gamma + step;
      if (trial > 1 - 1e-12)
        trial = 1;
      std::cout << "Homotopy " << iteration << ": gamma_trial=" << trial
                << ", step=" << step << std::endl;
      bool accepted = nominal.solve(solution, trial);
      history.push_back({double(iteration), trial, step, accepted ? 1. : 0.});
      if (accepted) {
        gamma = trial;
        ++consecutive;
      } else {
        step *= .5;
        consecutive = 0;
      }
      if (consecutive >= 10) {
        step /= .5;
        consecutive = 0;
      }
      if (step <= 1e-5)
        throw std::runtime_error("Homotopy step reached the failure threshold");
    }
    double residual = nominal.violation(solution, 1);
    std::filesystem::create_directories(output);
    std::ofstream file(output / "trajectory.csv");
    file << std::setprecision(17)
         << "t,x1,y1,theta1,x2,y2,theta2,x3,y3,theta3,x4,y4,theta4,v,a,phi,"
            "omega\n";
    for (int i = 0; i < N; ++i) {
      file << i * solution.back() / N;
      double x = solution[i * Q], y = solution[i * Q + 1];
      for (int b = 0; b < 4; ++b) {
        double t = solution[i * Q + 2 + b];
        if (b) {
          x -= 3 * cos(t);
          y -= 3 * sin(t);
        }
        file << ',' << x << ',' << y << ',' << t;
      }
      for (int j = 6; j < 10; ++j)
        file << ',' << solution[i * Q + j];
      file << '\n';
    }
    std::ofstream log(output / "homotopy.csv");
    log << "iteration,gamma_trial,step,accepted\n";
    for (auto row : history)
      log << row[0] << ',' << row[1] << ',' << row[2] << ',' << row[3] << '\n';
    std::cout << "Case 1: gamma=" << gamma << ", Tf=" << solution.back()
              << " s, constraint residual=" << residual << ", planning="
              << std::chrono::duration<double>(
                     std::chrono::steady_clock::now() - begin)
                     .count()
              << " s\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
