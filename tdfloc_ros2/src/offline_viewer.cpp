#include <iostream>
#include <spdlog/spdlog.h>
#include <spdlog/sinks/basic_file_sink.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <boost/program_options.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <tdfloc/util/config.hpp>
#include <tdfloc/util/logging.hpp>
#include <tdfloc/viewer/offline_viewer.hpp>

int main(int argc, char** argv) {
  using namespace boost::program_options;
  options_description desc("GLIM offline viewer");
  desc.add_options()                                                               //
    ("help", "produce help message")                                               //
    ("map_path", value<std::string>(), "Input map path (dump directory)")          //
    ("config", value<std::string>()->default_value("config/kd0520.yaml"), "YAML config file")  //
    ("debug", "Enable debug printing")                                             //
    ;

  positional_options_description po;
  po.add("map_path", 1);

  variables_map vm;
  store(command_line_parser(argc, argv).options(desc).positional(po).run(), vm);
  notify(vm);

  if (vm.count("help")) {
    std::cout << desc << std::endl;
    return 1;
  }

  // Setup logger
  auto logger = spdlog::stdout_color_mt("tdfloc");
  logger->sinks().push_back(tdfloc::get_ringbuffer_sink());
  if (vm.count("debug")) {
    logger->sinks().push_back(std::make_shared<spdlog::sinks::basic_file_sink_mt>("/tmp/offline_viewer_log.log", true));
    logger->set_level(spdlog::level::trace);
  }

  spdlog::set_default_logger(logger);

  std::string config_file = vm["config"].as<std::string>();
  if (config_file[0] != '/') {
    // relative to the tdfloc package share directory
    config_file = ament_index_cpp::get_package_share_directory("tdfloc") + "/" + config_file;
  }

  spdlog::info("config: {}", config_file);
  tdfloc::GlobalConfig::instance(config_file);

  std::string init_map_path;
  if (vm.count("map_path")) {
    init_map_path = vm["map_path"].as<std::string>();
    spdlog::info("map_path={}", init_map_path);
  }

  tdfloc::OfflineViewer viewer(init_map_path);
  viewer.wait();
}