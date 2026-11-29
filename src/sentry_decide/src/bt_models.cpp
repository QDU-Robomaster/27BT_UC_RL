#include "sentry_decide/application.hpp"
// 导出工厂实际注册的节点端口，供 Groot 等行为树编辑器加载。
#include <behaviortree_cpp/xml_parsing.h>

#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

#include "sentry_decide/bt_nodes.hpp"

int main(int argc, char** argv)
{
  try
  {
    if (argc > 2)
      throw std::runtime_error("用法：sentry_decide_bt_models [输出 XML 文件]；省略文件时输出到标准输出");

    BT::BehaviorTreeFactory factory;
    // 仅注册并导出类型，不创建或推进树，因此不需要 ROS 或执行接口。
    auto context = std::make_shared<sentry_decide::Context>();
    sentry_decide::register_nodes(factory, context);
    sentry_decide::register_application_nodes(factory, context, nullptr);
    const auto model = BT::writeTreeNodesModelXML(factory, false);
    if (argc == 1)
    {
      std::cout << model << '\n';
      if (!std::cout) throw std::runtime_error("节点模型写入标准输出失败");
    }
    else
    {
      std::ofstream output(argv[1], std::ios::trunc);
      if (!output) throw std::runtime_error(std::string("无法打开节点模型输出文件：") + argv[1]);
      output << model << '\n';
      output.close();
      if (!output) throw std::runtime_error(std::string("节点模型写入失败：") + argv[1]);
    }
    return 0;
  }
  catch (const std::exception& error)
  {
    std::cerr << "节点模型导出失败：" << error.what() << '\n';
    return 1;
  }
}
