/*
 * Storage.h
 *
 *  Created on: Jun 20, 2026
 *      Author: Black Mambi
 */

#ifndef INC_STORAGE_H_
#define INC_STORAGE_H_

#include <stdbool.h>
#include <stdio.h>
#include "fatfs.h"

bool storage_init(void);
bool storage_write_data(const char *data);

#endif /* STORAGE_H */

