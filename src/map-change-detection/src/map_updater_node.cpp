#include "map_change_detection/map_change_detection.hpp"
#include <std_msgs/String.h>
#include <chrono>
#include <sstream>

int main(int argc, char** argv) {

	ros::init(argc, argv, "map_checker_node");
	ros::NodeHandle nh("~");

	MapChangeDetection node(&nh);
	// Evaluation instrumentation only: no detection decisions are changed.
	auto diagnostics = nh.advertise<std_msgs::String>("diagnostics", 10);
	unsigned long processed_scans = 0;

	ROS_INFO("Node initializated. Entering the loop");

	ros::Rate loop_rate(10);

	while (ros::ok()) {
		ros::spinOnce();

		if (node.scan_handler->getNewScanFlag()) {
			auto started = std::chrono::steady_clock::now();
			node.detectChanges();
			const double elapsed_ms = std::chrono::duration<double, std::milli>(
				std::chrono::steady_clock::now() - started).count();
			std::ostringstream payload;
			payload << "{\"processed_scans\":" << ++processed_scans
				<< ",\"stamp\":" << std::fixed << ros::Time::now().toSec()
				<< ",\"detect_ms\":" << elapsed_ms << "}";
			std_msgs::String message;
			message.data = payload.str();
			diagnostics.publish(message);
		}

		if (node.readyForUpdate())
			node.scan_handler->setUpdateScanFlag(true);

		// Update time-related flag
		node.checkElapsedTime();

		if(node.getUpdateOnlineFlag())
			node.grid->updateMap();

		loop_rate.sleep();

	}

	return 0;
}
