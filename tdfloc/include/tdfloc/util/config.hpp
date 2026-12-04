#pragma once

#include <any>
#include <vector>
#include <string>
#include <memory>
#include <optional>

namespace tdfloc {

/**
 * @brief Configuration loader for a TDF-Loc YAML config file
 *
 * The file holds one section per module (`section: {key: value}`); modules read their
 * parameters with param(section, key). Values are converted to the type the module asks for
 * (bool, int, double, string, vectors, Eigen vectors / quaternions / TUM poses).
 */
class Config {
public:
  /**
   * @brief Load a YAML config file
   * @param config_filename  Path of the YAML file (empty = empty config)
   */
  Config(const std::string& config_filename);
  virtual ~Config();

  /**
   * @brief Get a parameter
   * @param  module_name Module name
   * @param  param_name  Parameter name
   * @return             Parameter value if the param is found, otherwise nullopt
   */
  template <typename T>
  std::optional<T> param(const std::string& module_name, const std::string& param_name) const;

  /**
   * @brief Get a parameter with default value
   * @param  module_name   Module name
   * @param  param_name    Parameter name
   * @param  default_value Default value
   * @return               Parameter value if the param is found, otherwise the default value
   */
  template <typename T>
  T param(const std::string& module_name, const std::string& param_name, const T& default_value) const;

  /**
   * @brief Get a parameter
   * @note  If the parameter is not found, this method aborts the program
   * @param  module_name   Module name
   * @param  param_name    Parameter name
   * @return               Returns the parameter value
   */
  template <typename T>
  T param_cast(const std::string& module_name, const std::string& param_name) const;

  /**
   * @brief Get a parameter from a nested module
   * @param  nested_module_names Nested module names
   * @param  param_name          Parameter name
   * @return                     Parameter value if the param is found, otherwise nullopt
   */
  template <typename T>
  std::optional<T> param_nested(const std::vector<std::string>& nested_module_names, const std::string& param_name) const;

  /**
   * @brief Get a parameter from a nested module with default value
   * @param  nested_module_names Nested module names
   * @param  param_name          Parameter name
   * @param  default_value       Default value
   * @return                     Parameter value if the param is found, otherwise the default value
   */
  template <typename T>
  T param_nested(const std::vector<std::string>& nested_module_names, const std::string& param_name, const T& default_value) const;

  /**
   * @brief Get a parameter
   * @note  If the parameter is not found, this method aborts the program
   * @param  nested_module_names Nested module names
   * @param  param_name          Parameter name
   * @return                     Returns the parameter value
   */
  template <typename T>
  T param_cast_nested(const std::vector<std::string>& nested_module_names, const std::string& param_name) const;

  /**
   * @brief Override a parameter value
   * @note  This parameter override is volatile and does not make any changes on the YAML file
   * @param module_name  Module name
   * @param param_name   Parameter name
   * @param value        Value to override the parameter
   * @return             True if the parameter exists, otherwise false
   */
  template <typename T>
  bool override_param(const std::string& module_name, const std::string& param_name, const T& value);

  /**
   * @brief Save the config parameters (including runtime overrides) as a YAML file
   * @param path  Destination path
   */
  void save(const std::string& path) const;

protected:
  std::any config;  ///< YAML::Node (kept opaque to avoid exposing yaml-cpp)
};

/**
 * @brief The config file of the running process (all modules read the same file)
 */
class GlobalConfig : public Config {
private:
  GlobalConfig(const std::string& config_file) : Config(config_file) {}
  virtual ~GlobalConfig() override {}

public:
  /**
   * @brief Load (on first call, or when override_path is set) and return the global config
   * @param config_file   YAML config file. A directory means <dir>/config.yaml (config dumps).
   * @param override_path Reload from config_file even if a config is already loaded
   */
  static GlobalConfig* instance(const std::string& config_file = std::string(), bool override_path = false);

  /**
   * @brief Path of the config file. Every module's parameters are in the same file; config_name
   *        (e.g. "config_odometry") only says which module asks.
   */
  static std::string get_config_path(const std::string& config_name);

  /**
   * @brief Save the effective configuration (including runtime overrides) as <path>/config.yaml
   * @param path Destination directory
   */
  void dump(const std::string& path);

private:
  static GlobalConfig* inst;
};

}  // namespace tdfloc
