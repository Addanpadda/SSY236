#include "tiago_the_explorer/behaviours/calculate_symbol_values_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

CalculateSymbolValuesBehaviour::CalculateSymbolValuesBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh)
{}

PortsList CalculateSymbolValuesBehaviour::providedPorts()
{
    return { InputPort<std::vector<tiago_the_explorer::msg::Object>>("visible_objects"),
             OutputPort<std::vector<robot_swiss_knife_msgs::msg::Fluent>>("scene_symbols") };
}

NodeStatus CalculateSymbolValuesBehaviour::tick()
{
    std::vector<tiago_the_explorer::msg::Object> visible_objects;
    this->getInput("visible_objects", visible_objects);

    std::vector<robot_swiss_knife_msgs::msg::Fluent> scene_symbols;

    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    // TODO: Copy the implementation of this behaviour from Assignment 3
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    // Record every newly detected physical object in the knowledge base (even standalone objects
    // like bookshelf or trash can that don't have a pairwise on/leftOf/rightOf relation yet).
    for (const auto &obj : visible_objects)
    {
        if (obj.name == "ground_plane" || obj.name == "tiago")
        {
            continue;
        }
        robot_swiss_knife_msgs::msg::Fluent &fluent = scene_symbols.emplace_back();
        fluent.name = "found";
        fluent.value = "true";

        robot_swiss_knife_msgs::msg::KnowledgeItem &param = fluent.params.emplace_back();
        param.name = "Object";
        param.value = obj.name;
    }

    for(size_t ix = 0; ix < visible_objects.size(); ++ix)
		for(size_t jx = 0; jx < visible_objects.size(); ++jx){
			if(ix == jx)
				continue;
			tiago_the_explorer::msg::Object obj1 = visible_objects[ix];
			tiago_the_explorer::msg::Object obj2 = visible_objects[jx];
			if (obj1.name == "ground_plane" || obj2.name == "ground_plane" ||
			    obj1.name == "tiago" || obj2.name == "tiago")
			{
				continue;
			}

			//check each prediacte
			if (SymbolLibrary::on(obj1, obj2, this->node)){
                robot_swiss_knife_msgs::msg::Fluent &fluent = scene_symbols.emplace_back();
                fluent.name = "on";
                fluent.value = obj2.name;

                robot_swiss_knife_msgs::msg::KnowledgeItem &param = fluent.params.emplace_back();
                param.name = "Object";
                param.value = obj1.name;
            }
            if (SymbolLibrary::leftOf(obj1, obj2, this->node)){
                robot_swiss_knife_msgs::msg::Fluent &fluent = scene_symbols.emplace_back();
                fluent.name = "leftOf";
                fluent.value = obj2.name;

                robot_swiss_knife_msgs::msg::KnowledgeItem &param = fluent.params.emplace_back();
                param.name = "Object";
                param.value = obj1.name;
            }
            if (SymbolLibrary::rightOf(obj1, obj2, this->node)){
                robot_swiss_knife_msgs::msg::Fluent &fluent = scene_symbols.emplace_back();
                fluent.name = "rightOf";
                fluent.value = obj2.name;

                robot_swiss_knife_msgs::msg::KnowledgeItem &param = fluent.params.emplace_back();
                param.name = "Object";
                param.value = obj1.name;
            }
		}

    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    if (scene_symbols.size() == 0)
    {
        return NodeStatus::FAILURE;
    }

    this->setOutput("scene_symbols", scene_symbols);
    return NodeStatus::SUCCESS;
}

CreateRosNodePlugin(CalculateSymbolValuesBehaviour, "CalculateSymbolValuesBehaviour");
