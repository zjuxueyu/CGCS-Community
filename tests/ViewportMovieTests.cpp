// CPU-only regression tests for the common viewport playback and export sampler.
// This translation unit needs only the project include paths and Qt Core/Gui.
#include "postprocessing/ViewportMovie.h"

#include <iostream>
#include <stdexcept>

namespace {

using gt::movie::Coordinates;
using gt::math::Vector3;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

void sampleTime() {
    struct Step { double loadFactor; };
    const std::vector<Step> steps{{0.}, {.010}, {.020}, {.023}};
    const auto lastInterval = gt::movie::frameAt(steps, .0215);
    check(lastInterval.index == 2 && std::abs(lastInterval.fraction - .5) < 1.e-10,
          "short final step sampled at wrong time");
    check(gt::movie::frameAt(steps, -.1).index == 0
          && gt::movie::frameAt(steps, .1).index == 3, "time range clipping");
    const auto exact = gt::movie::frameAt(steps, .010);
    check(exact.index == 1 && exact.fraction == 0., "exact saved step should not blend");
    for (int i = 23; i >= 0; --i) {
        const double time = i * .001;
        const auto frame = gt::movie::frameAt(steps, time);
        check(std::abs(gt::movie::timeAt(steps, frame.index, frame.fraction) - time) < 1.e-12,
              "reverse playback time drift");
    }
}

void sampleRigidAndFlexible() {
    std::vector<gt::model::GeneralizedNode> nodes(3);
    auto add = [&](int node, int id) {
        gt::model::Subnode point;
        point.id = id;
        nodes[node].subnodes.push_back(point);
    };
    // A tetrahedron rotating about its translating center, a two-point axis
    // reversing direction, and a free point use the same solved coordinate map.
    Coordinates a, b, out;
    const Eigen::Vector3d axis = Eigen::Vector3d(1., -2., .5).normalized();
    const Vector3 translation(3., 1., -2.);
    a[1] = Vector3(1., 0., 0.);
    a[2] = Vector3(0., 2., 0.);
    a[3] = Vector3(0., 0., 3.);
    a[4] = Vector3(-1., -2., -3.);
    for (int id = 1; id <= 4; ++id) {
        add(0, id);
        b[id] = Eigen::AngleAxisd(2.1, axis) * a.at(id) + translation;
    }
    add(1, 5);
    add(1, 6);
    a[5] = b[6] = Vector3(0., 0., -1.);
    a[6] = b[5] = Vector3(0., 0., 1.);
    add(2, 7);
    a[7] = Vector3(1., 3., 5.);
    b[7] = Vector3(3., 0., 6.);
    for (double t : {0., .25, .5, .9, 1.}) {
        gt::movie::interpolate(nodes, a, b, t, out);
        for (int id = 1; id <= 4; ++id) {
            const Vector3 expected = Eigen::AngleAxisd(2.1 * t, axis) * a.at(id) + t * translation;
            check((out.at(id) - expected).norm() < 1.e-10, "rigid orientation/translation");
        }
        check(std::abs((out.at(5) - out.at(6)).norm() - 2.) < 1.e-10, "antiparallel axis collapsed");
        check((out.at(7) - (1. - t) * a.at(7) - t * b.at(7)).norm() < 1.e-10,
              "independent point interpolation");
    }
}

} // namespace

int main() {
    try {
        sampleTime();
        sampleRigidAndFlexible();
        std::cout << "Viewport movie sampling passed.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
