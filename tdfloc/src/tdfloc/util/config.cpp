#include <tdfloc/util/config.hpp>

#include <mutex>
#include <fstream>
#include <boost/filesystem.hpp>
#include <yaml-cpp/yaml.h>
#include <tdfloc/util/config_impl.hpp>

namespace tdfloc {

GlobalConfig* GlobalConfig::inst = nullptr;

namespace config_detail {

std::recursive_mutex& mutex() {
  static std::recursive_mutex m;
  return m;
}

YAML::Node child(const YAML::Node& parent, const std::string& key) {
  if (!parent.IsDefined() || !parent.IsMap()) {
    return YAML::Node(YAML::NodeType::Undefined);
  }
  // The const overload does not insert. For a missing key it returns an invalid ("zombie") node on
  // which Type()/reset() throw, so hand back a valid undefined node instead.
  const YAML::Node value = parent[key];
  if (!value.IsDefined()) {
    return YAML::Node(YAML::NodeType::Undefined);
  }
  return value;
}

std::string to_string(const YAML::Node& node) {
  YAML::Emitter out;
  out.SetMapFormat(YAML::Flow);
  out.SetSeqFormat(YAML::Flow);
  out << node;
  return out.c_str();
}

}  // namespace config_detail

Config::Config(const std::string& config_filename) {
  YAML::Node root(YAML::NodeType::Map);
  if (!config_filename.empty()) {
    try {
      root.reset(YAML::LoadFile(config_filename));
    } catch (const YAML::BadFile&) {
      spdlog::error("failed to open {}", config_filename);
    } catch (const YAML::Exception& e) {
      spdlog::critical("failed to parse {}: {}", config_filename, e.what());
      abort();
    }
  }
  if (!root.IsMap()) {
    if (root.IsDefined() && !root.IsNull()) {
      spdlog::error("{} is not a key/value map; ignored", config_filename);
    }
    root.reset(YAML::Node(YAML::NodeType::Map));
  }

  config = root;
}

Config::~Config() {}

void Config::save(const std::string& path) const {
  std::lock_guard<std::recursive_mutex> lock(config_detail::mutex());
  YAML::Emitter out;
  out.SetSeqFormat(YAML::Flow);
  out << std::any_cast<const YAML::Node&>(config);

  std::ofstream ofs(path);
  ofs << out.c_str() << std::endl;
}

DEFINE_CONFIG_IO_SPECIALIZATION(bool)
DEFINE_CONFIG_IO_SPECIALIZATION(int)
DEFINE_CONFIG_IO_SPECIALIZATION(size_t)
DEFINE_CONFIG_IO_SPECIALIZATION(float)
DEFINE_CONFIG_IO_SPECIALIZATION(double)
DEFINE_CONFIG_IO_SPECIALIZATION(std::string)
DEFINE_CONFIG_IO_SPECIALIZATION(std::vector<bool>)
DEFINE_CONFIG_IO_SPECIALIZATION(std::vector<int>)
DEFINE_CONFIG_IO_SPECIALIZATION(std::vector<double>)
DEFINE_CONFIG_IO_SPECIALIZATION(std::vector<std::string>)

DEFINE_CONFIG_IO_SPECIALIZATION(Eigen::Vector2d)
DEFINE_CONFIG_IO_SPECIALIZATION(Eigen::Vector3d)
DEFINE_CONFIG_IO_SPECIALIZATION(Eigen::Vector4d)
DEFINE_CONFIG_IO_SPECIALIZATION(Eigen::Quaterniond)
DEFINE_CONFIG_IO_SPECIALIZATION(Eigen::Isometry3d)

DEFINE_CONFIG_IO_SPECIALIZATION(std::vector<Eigen::Isometry3d>)

GlobalConfig* GlobalConfig::instance(const std::string& config_file, bool override_path) {
  if (inst == nullptr || override_path) {
    if (inst) {
      delete inst;
    }

    std::string path = config_file;
    if (!path.empty() && boost::filesystem::is_directory(path)) {
      path += "/config.yaml";
    }
    inst = new GlobalConfig(path);
    inst->override_param("global", "config_file", path);
  }
  return inst;
}

std::string GlobalConfig::get_config_path(const std::string& config_name) {
  return instance()->param<std::string>("global", "config_file", "");
}

void GlobalConfig::dump(const std::string& path) {
  spdlog::debug("dumping config to {}", path);
  boost::filesystem::create_directories(path);
  this->save(path + "/config.yaml");
}

}  // namespace tdfloc
