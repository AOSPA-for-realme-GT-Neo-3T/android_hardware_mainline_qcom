// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * Tests for the paths exposed by the HexagonFS builder.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#include "../hexagonrpcd/hexagonfs.h"
#include "../hexagonrpcd/rpcd_builder.h"

static struct hexagonfs_dirent *find_child(struct hexagonfs_dirent *dir,
					   const char *name)
{
	size_t i;

	if (dir == NULL || dir->ops != &hexagonfs_virt_dir_ops)
		return NULL;

	for (i = 0; dir->u.dir[i] != NULL; i++) {
		if (strcmp(dir->u.dir[i]->name, name) == 0)
			return dir->u.dir[i];
	}

	return NULL;
}

static int check_registry_dir(struct hexagonfs_dirent *dir)
{
	static const char *const names[] = {
		"registry",
		"sns_reg_version",
		"parsed_file_list.csv",
	};
	size_t i, j;
	bool found;

	if (dir == NULL || dir->ops != &hexagonfs_virt_dir_ops)
		return 1;

	for (i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
		found = false;
		for (j = 0; j < 3 && dir->u.dir[j] != NULL; j++) {
			if (strcmp(dir->u.dir[j]->name, names[i]) == 0) {
				found = true;
				break;
			}
		}
		if (!found)
			return 1;
	}

	if (dir->u.dir[3] != NULL)
		return 1;

	return 0;
}

int main(void)
{
	struct hexagonfs_dirent *root, *persist, *sensors, *registry;

	root = construct_root_dir("/test", "adsp");
	if (root == NULL)
		return 1;

	persist = find_child(root, "persist");
	sensors = find_child(persist, "sensors");
	registry = find_child(sensors, "registry");

	return check_registry_dir(registry);
}
