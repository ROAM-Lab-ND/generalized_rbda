// Writes random valid states and the library's forward/inverse dynamics, for kkt_check.py.
// Usage: dump_states <samples> <out file> <urdf>...
#include <fstream>
#include <iomanip>
#include <iostream>

#include "grbda/Dynamics/ClusterTreeModel.h"
#include "grbda/Dynamics/RigidBodyTreeModel.h"

using namespace grbda;

static void row(std::ofstream &f, const char *tag, const DVec<double> &x)
{
    f << tag;
    for (int i = 0; i < x.size(); i++)
        f << ' ' << x[i];
    f << '\n';
}

int main(int argc, char **argv)
{
    if (argc < 4)
        return 2;
    const int samples = std::stoi(argv[1]);
    std::ofstream f(argv[2]);
    f << std::setprecision(17);
    srand(1);
    for (int a = 3; a < argc; a++)
    {
        ClusterTreeModel<double> model{std::string(argv[a])};
        RigidBodyTreeModel<double> tree(model, FwdDynMethod::LagrangeMultiplierEigen);
        f << "system " << argv[a] << '\n';
        for (const auto &node : tree.rigidBodyNodes())
            f << "joint " << node->joint_->name() << ' ' << node->position_index_ << ' '
              << node->joint_->numPositions() << ' ' << node->velocity_index_ << ' '
              << node->joint_->numVelocities() << '\n';
        for (int s = 0; s < samples; s++)
        {
            ModelState<double> state, spanning;
            for (const auto &cluster : model.clusters())
            {
                JointState<double> js = cluster->joint_->randomJointState();
                state.push_back(js);
                spanning.push_back(cluster->joint_->toSpanningTreeState(js));
            }
            const auto qv = modelStateToVector(spanning);
            model.setState(state);
            model.forwardKinematics();
            DMat<double> G = DMat<double>::Zero(0, 0);
            for (const auto &cluster : model.clusters())
                G = appendEigenMatrix(G, cluster->joint_->G());
            const DVec<double> tau_span = 10. * DVec<double>::Random(tree.getNumDegreesOfFreedom());
            const DVec<double> tau = G.transpose() * tau_span;
            const DVec<double> ydd = model.forwardDynamics(tau);
            DVec<double> qdd = DVec<double>::Zero(0);
            for (const auto &c : model.clusters())
            {
                const DVec<double> qdd_c = c->joint_->G() * ydd.segment(c->velocity_index_, c->num_velocities_) + c->joint_->g();
                qdd = appendEigenVector(qdd, qdd_c);
            }
            const DVec<double> tau_id = model.inverseDynamics(ydd);
            row(f, "q", qv.first);
            row(f, "v", qv.second);
            row(f, "tau_span", tau_span);
            row(f, "qdd", qdd);
            row(f, "tau", tau);
            row(f, "tau_id", tau_id);
        }
    }
    std::cout << "[dump_states] wrote " << argc - 3 << " systems x " << samples << " states" << std::endl;
    return 0;
}
