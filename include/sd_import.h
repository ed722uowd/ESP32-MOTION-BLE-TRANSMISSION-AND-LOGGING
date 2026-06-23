#pragma once

void close_file();
bool open_next_file();
bool mount_sd();
void handle_write_error();
void handle_SD_removed();
uint16_t count_files();