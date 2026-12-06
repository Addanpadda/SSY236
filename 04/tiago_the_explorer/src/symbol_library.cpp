#include "tiago_the_explorer/symbol_library.hpp"

std::vector<std::string> symbol_names = {"on", "leftOf", "rightOf"};

bool SymbolLibrary::on(tiago_the_explorer::msg::Object obj1, tiago_the_explorer::msg::Object obj2, rclcpp::Node::SharedPtr)
{
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    // TODO: Copy your implementation of the on predicate from Assignment 3
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    //check if objects are the same
	if(obj1.name == obj2.name)
		return false;

	const auto &c1 = obj1.bbox.center.position;
    const auto &c2 = obj2.bbox.center.position;

    double obj2_min_x = c2.x - obj2.bbox.size.x / 2.0;
    double obj2_max_x = c2.x + obj2.bbox.size.x / 2.0;
    double obj2_min_y = c2.y - obj2.bbox.size.y / 2.0;
    double obj2_max_y = c2.y + obj2.bbox.size.y / 2.0;

    bool in_x = (c1.x >= obj2_min_x) && (c1.x <= obj2_max_x);
    bool in_y = (c1.y >= obj2_min_y) && (c1.y <= obj2_max_y);

    double tol = 0.05;
    double top_obj2 = c2.z + obj2.bbox.size.z / 2.0;
    double bottom_obj1 = c1.z - obj1.bbox.size.z / 2.0;
    bool on_z = std::abs(top_obj2 - bottom_obj1) <= tol;

    return in_x && in_y && on_z;

    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
}

bool SymbolLibrary::leftOf(tiago_the_explorer::msg::Object obj1, tiago_the_explorer::msg::Object obj2, rclcpp::Node::SharedPtr)
{
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    // TODO: Copy your implementation of the leftOf predicate from Assignment 3
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    //check if objects are the same
	if(obj1.name == obj2.name)
		return false;
	
    const auto &c1 = obj1.bbox.center.position;
    const auto &c2 = obj2.bbox.center.position;

    double x_tol = 0.6;
    double z_tol = 0.05;

    double obj1_right_y = c1.y - obj1.bbox.size.y / 2.0;
    double obj2_left_y = c2.y + obj2.bbox.size.y / 2.0;
    bool is_left = obj1_right_y >= obj2_left_y;

    bool x_align = std::abs(c1.x - c2.x) <= x_tol;

    double obj1_bot = c1.z - obj1.bbox.size.z / 2.0;
    double obj2_bot = c2.z - obj2.bbox.size.z / 2.0;
    bool z_align = std::abs(obj1_bot - obj2_bot) <= z_tol;

    return is_left && x_align && z_align;

    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
}

bool SymbolLibrary::rightOf(tiago_the_explorer::msg::Object obj1, tiago_the_explorer::msg::Object obj2, rclcpp::Node::SharedPtr)
{
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    // TODO: Copy your implementation of the rightOf predicate from Assignment 3
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    return SymbolLibrary::leftOf(obj2, obj1, nullptr);

    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
}
