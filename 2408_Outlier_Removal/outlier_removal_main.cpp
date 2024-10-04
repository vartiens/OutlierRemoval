#include "outlier_removal.h"

int parse_command_line_arguments(int argc, char **argv_ptr[], RGBD_Image_Filtering& rgbd_image_filtering) {
	int config_file_specified = 0;

	// No Error checking is done!!!
	int cur_arg_index = 1;
	while (cur_arg_index < argc) {
		if (!strcmp((*argv_ptr)[cur_arg_index], "-config")) {
			rgbd_image_filtering.set_config_file((*argv_ptr)[++cur_arg_index]);
			config_file_specified = 1;
		}
		cur_arg_index++;
	}
	return config_file_specified;
}
int main(int argc, char* argv[]) {
	RGBD_Image_Filtering rgbd_image_filtering;

	if (parse_command_line_arguments(argc, &argv, rgbd_image_filtering))
		rgbd_image_filtering.process_rgbd_image_filtering();
	else {
		fprintf(stderr, "[main] No configuration file is given properly. Exiting...\n");
		exit(-1);
	}

	// TODO: New way of loading config from data dir
	/*if (true)
		rgbd_image_filtering.process_rgbd_image_filtering();
	else {
		fprintf(stderr, "[main] No configuration file is given properly. Exiting...\n");
		exit(-1);
	}*/
}