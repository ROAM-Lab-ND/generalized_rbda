// Fig. 13: ankle torque of the MIT Humanoid leg for the exact, approximate and rotor-free models.
// Own driver on the library's models. The authors' program (Benchmarking/Legacy/src/
// accuracyBenchmarkEndEffectorTracking.cpp, deleted in fc82159) had the same trajectory, models and
// file format, but it stops on the current library: the knee-ankle cluster is now an implicit
// constraint and wants spanning positions. They are q = G y here, because G is constant.
#include <fstream>
#include <iostream>

#include "grbda/Dynamics/ReflectedInertiaTreeModel.h"
#include "grbda/Robots/MIT_Humanoid_Leg.hpp"

using namespace grbda;

static void setState(ClusterTreeModel<> &model, double p, double v)
{
    ModelState<> state;
    for (const auto &c : model.clusters())
    {
        const auto con = c->joint_->cloneLoopConstraint();
        const DVec<double> y = DVec<double>::Constant(c->num_velocities_, p);
        const DVec<double> yd = DVec<double>::Constant(c->num_velocities_, v);
        if (con->isExplicit())
        {
            state.push_back(JointState<>(JointCoordinate<>(y, false), JointCoordinate<>(yd, false)));
            continue;
        }
        con->updateJacobians(JointCoordinate<>(DVec<double>::Zero(con->numSpanningPos()), true));
        const DVec<double> q = con->G() * y;
        if (!con->isValidSpanningPosition(JointCoordinate<>(q, true)))
            throw std::runtime_error("q = G y does not satisfy the loop constraint");
        state.push_back(JointState<>(JointCoordinate<>(q, true), JointCoordinate<>(yd, false)));
    }
    model.setState(state);
}

int main(int argc, char **argv)
{
    if (argc < 2)
        return 2;
    std::ofstream f(argv[1]);
    ClusterTreeModel<> exact = MIT_Humanoid_Leg<>().buildClusterTreeModel();
    ReflectedInertiaTreeModel<> diag(exact, RotorInertiaApproximation::DIAGONAL);
    ReflectedInertiaTreeModel<> none(exact, RotorInertiaApproximation::NONE);
    const int nv = exact.getNumDegreesOfFreedom();
    const double A = 0.5, w = 1.5 * 2. * M_PI, dt = 5e-4;
    for (double t = 0; t <= 5.0; t += dt)
    {
        const double p = A * sin(w * t), v = A * w * cos(w * t);
        const DVec<double> y = DVec<double>::Constant(nv, p), yd = DVec<double>::Constant(nv, v);
        const DVec<double> ydd = DVec<double>::Constant(nv, -A * w * w * sin(w * t));
        setState(exact, p, v);
        diag.setIndependentStates(y, yd);
        none.setIndependentStates(y, yd);
        f << w << ' ' << t << ' ' << exact.inverseDynamics(ydd).transpose() << ' '
          << diag.inverseDynamics(ydd).transpose() << ' '
          << none.inverseDynamics(ydd).transpose() << '\n';
    }
    std::cout << "[fig13] done" << std::endl;
    return 0;
}
