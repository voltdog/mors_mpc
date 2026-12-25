#pragma once

#include <Eigen/Core>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <stdexcept>
#include <string>

namespace mors::config {

// Accept a legacy scalar or gains in [ABAD, HIP, KNEE] order.
inline Eigen::Vector3d read_joint_pd_gains(const YAML::Node& wbic, const char* key)
{
    const std::string parameter = std::string("wbic.") + key;
    try {
        const auto node = wbic[key];
        if (!node || (!node.IsScalar() && !node.IsSequence())) {
            throw std::invalid_argument(parameter + ": expected a scalar or [ABAD, HIP, KNEE]");
        }
        if (node.IsSequence() && node.size() != 3) {
            throw std::invalid_argument(parameter + ": expected exactly 3 elements [ABAD, HIP, KNEE]");
        }

        Eigen::Vector3d gains;
        for (int joint = 0; joint < 3; ++joint) {
            const double value = (node.IsScalar() ? node : node[joint]).as<double>();
            if (!std::isfinite(value) || value < 0.0) {
                throw std::invalid_argument(parameter + "[" + std::to_string(joint) +
                                            "]: expected a finite, nonnegative number");
            }
            gains[joint] = value;
        }
        return gains;
    } catch (const YAML::Exception& error) {
        throw std::invalid_argument(parameter + ": expected numeric gains: " + error.what());
    }
}

} // namespace mors::config
