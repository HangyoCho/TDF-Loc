#pragma once

#include <tdfloc/util/config.hpp>

#include <mutex>
#include <sstream>
#include <spdlog/spdlog.h>
#include <yaml-cpp/yaml.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <tdfloc/util/convert_to_string.hpp>

namespace tdfloc {

namespace {

// IO traits
template <typename T>
struct traits {
  using InType = T;
  using OutType = T;

  static std::optional<OutType> convert(const InType& in) { return in; }

  static InType invert(const OutType& value) { return value; }
};

// General Eigen IO
template <typename T, int N, int M>
struct traits<Eigen::Matrix<T, N, M>> {
  using InType = std::vector<double>;
  using OutType = Eigen::Matrix<T, N, M>;

  static std::optional<OutType> convert(const InType& in) {
    if (in.size() != N * M) {
      return std::nullopt;
    }
    return Eigen::Map<const OutType>(in.data());
  }

  static std::vector<double> invert(const OutType& value) { return std::vector<double>(value.data(), value.data() + N * M); }
};

// Eigen Quaternion IO
template <typename T>
struct traits<Eigen::Quaternion<T>> {
  using InType = std::vector<double>;
  using OutType = Eigen::Quaternion<T>;

  static std::optional<OutType> convert(const InType& in) {
    if (in.size() != 4) {
      return std::nullopt;
    }

    return OutType(in.data()).normalized();
  }

  static std::vector<double> invert(const OutType& value) { return std::vector<double>{value.x(), value.y(), value.z(), value.w()}; }
};

// Eigen Isometry (TUM format [x, y, z, qx, qy, qz, qw])
template <typename T>
struct traits<Eigen::Transform<T, 3, Eigen::Isometry>> {
  using InType = std::vector<double>;
  using OutType = Eigen::Transform<T, 3, Eigen::Isometry>;

  static std::optional<OutType> convert(const InType& in) {
    if (in.size() != 7) {
      return std::nullopt;
    }

    OutType se3 = OutType::Identity();
    se3.translation() = Eigen::Map<const Eigen::Matrix<T, 3, 1>>(in.data());
    se3.linear() = Eigen::Quaternion<T>(in.data() + 3).normalized().toRotationMatrix();
    return se3;
  }

  static std::vector<double> invert(const OutType& value) {
    Eigen::Matrix<T, 3, 1> t = value.translation();
    Eigen::Quaternion<T> q(value.linear());
    return std::vector<double>{t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w()};
  }
};

template <>
struct traits<std::vector<Eigen::Isometry3d>> {
  using InType = std::vector<double>;
  using OutType = std::vector<Eigen::Isometry3d>;

  static std::optional<OutType> convert(const InType& in) {
    if (in.size() % 7) {
      return std::nullopt;
    }

    OutType poses(in.size() / 7);
    for (int i = 0; i < poses.size(); i++) {
      poses[i].setIdentity();
      poses[i].translation() << in[i * 7], in[i * 7 + 1], in[i * 7 + 2];
      poses[i].linear() = Eigen::Quaterniond(in[i * 7 + 6], in[i * 7 + 3], in[i * 7 + 4], in[i * 7 + 5]).normalized().toRotationMatrix();
    }

    return poses;
  }

  static std::vector<double> invert(const OutType& value) {
    std::vector<double> values(value.size() * 7);
    for (int i = 0; i < value.size(); i++) {
      Eigen::Vector3d t = value[i].translation();
      Eigen::Quaterniond q(value[i].linear());

      values[i * 7] = t.x();
      values[i * 7 + 1] = t.y();
      values[i * 7 + 2] = t.z();
      values[i * 7 + 3] = q.x();
      values[i * 7 + 4] = q.y();
      values[i * 7 + 5] = q.z();
      values[i * 7 + 6] = q.w();
    }

    return values;
  }
};

}  // namespace

namespace config_detail {
/// Guards all YAML node access (yaml-cpp nodes are not safe for concurrent use). Defined in config.cpp.
std::recursive_mutex& mutex();
/// Child `key` of a map node without inserting it (undefined node if absent).
YAML::Node child(const YAML::Node& parent, const std::string& key);
/// True if the node holds a value (defined and not null).
inline bool has_value(const YAML::Node& node) {
  return node.IsDefined() && !node.IsNull();
}
/// One-line (flow style) text of a node, for logs.
std::string to_string(const YAML::Node& node);

/// Converts a node to T. Logs and returns nullopt if it cannot be read as T.
template <typename T>
std::optional<T> decode(const YAML::Node& node, const std::string& where) {
  try {
    auto value = traits<T>::convert(node.as<typename traits<T>::InType>());
    if (!value) {
      spdlog::error("[config] {}: value {} has the wrong number of elements", where, to_string(node));
    }
    return value;
  } catch (const YAML::Exception&) {
    spdlog::error("[config] {}: value {} has the wrong type", where, to_string(node));
    return std::nullopt;
  }
}
}  // namespace config_detail

template <typename T>
std::optional<T> Config::param(const std::string& module_name, const std::string& param_name) const {
  return param_nested<T>(std::vector<std::string>{module_name}, param_name);
}

template <typename T>
T Config::param(const std::string& module_name, const std::string& param_name, const T& default_value) const {
  auto found = param<T>(module_name, param_name);
  if (!found) {
    spdlog::warn("param {}/{} not found", module_name, param_name);
    spdlog::warn("use default_value={}", convert_to_string(default_value));
    return default_value;
  }

  spdlog::debug("param {}/{}={}", module_name, param_name, convert_to_string(found.value()));
  return found.value();
}

template <typename T>
T Config::param_cast(const std::string& module_name, const std::string& param_name) const {
  auto found = param<T>(module_name, param_name);
  if (!found) {
    spdlog::critical("param {}/{} not found", module_name, param_name);
    abort();
  }

  spdlog::debug("param {}/{}={}", module_name, param_name, convert_to_string(found.value()));
  return *found;
}

template <typename T>
bool Config::override_param(const std::string& module_name, const std::string& param_name, const T& value) {
  std::lock_guard<std::recursive_mutex> lock(config_detail::mutex());
  YAML::Node& root = std::any_cast<YAML::Node&>(config);

  root[module_name][param_name] = traits<T>::invert(value);
  return true;
}

template <typename T>
std::optional<T> Config::param_nested(const std::vector<std::string>& nested_module_names, const std::string& param_name) const {
  std::lock_guard<std::recursive_mutex> lock(config_detail::mutex());

  std::string where;
  for (const auto& name : nested_module_names) {
    where += name + "/";
  }
  where += param_name;

  YAML::Node node = std::any_cast<const YAML::Node&>(config);
  for (const auto& name : nested_module_names) {
    node.reset(config_detail::child(node, name));
  }
  node.reset(config_detail::child(node, param_name));
  if (!config_detail::has_value(node)) {
    return std::nullopt;
  }

  return config_detail::decode<T>(node, where);
}

template <typename T>
T Config::param_nested(const std::vector<std::string>& nested_module_names, const std::string& param_name, const T& default_value) const {
  auto found = param_nested<T>(nested_module_names, param_name);
  if (!found) {
    std::stringstream param_name;
    for (const auto& module_name : nested_module_names) {
      param_name << module_name << "/";
    }
    spdlog::warn("param {} not found", param_name.str());
    spdlog::warn("use default_value={}", convert_to_string(default_value));
    return default_value;
  }

  return found.value();
}

template <typename T>
T Config::param_cast_nested(const std::vector<std::string>& nested_module_names, const std::string& param_name) const {
  auto found = param_nested<T>(nested_module_names, param_name);
  if (!found) {
    std::stringstream param_name;
    for (const auto& module_name : nested_module_names) {
      param_name << module_name << "/";
    }
    spdlog::critical("param {} not found", param_name.str());
    abort();
  }
  return *found;
}

#define DEFINE_CONFIG_IO_SPECIALIZATION(TYPE)                                                                                                  \
  template std::optional<TYPE> Config::param(const std::string& module_name, const std::string& param_name) const;                             \
  template TYPE Config::param(const std::string&, const std::string&, const TYPE&) const;                                                      \
  template TYPE Config::param_cast(const std::string&, const std::string&) const;                                                              \
  template std::optional<TYPE> Config::param_nested(const std::vector<std::string>& nested_module_names, const std::string& param_name) const; \
  template TYPE Config::param_nested(const std::vector<std::string>&, const std::string&, const TYPE&) const;                                  \
  template TYPE Config::param_cast_nested(const std::vector<std::string>&, const std::string&) const;                                          \
  template bool Config::override_param(const std::string&, const std::string&, const TYPE&);

}  // namespace tdfloc
