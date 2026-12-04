/*

  tooltable.c - file based tooltable, LinuxCNC format

  Part of grblHAL

  Copyright (c) 2025-2026 Terje Io

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  grblHAL is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with grblHAL. If not, see <http://www.gnu.org/licenses/>.

*/

#include "driver.h"

#if TOOLTABLE_ENABLE == 1

#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#if SDCARD_ENABLE
#include "sdcard/sdcard.h"
#endif

#include "grbl/strutils.h"
#include "grbl/gcode.h"
#include "grbl/core_handlers.h"
#include "grbl/state_machine.h"
#include "grbl/task.h"

static bool loaded = false;
static uint32_t n_pockets = 1;
static tool_pocket_t pocket0, *pockets = &pocket0;
static tool_id_t current_tool = 0;
static char filename[] = "/linuxcnc/tooltable.tbl";

static tool_select_ptr tool_select;
static on_tool_changed_ptr on_tool_changed;
static on_vfs_mount_ptr on_vfs_mount;
static on_report_options_ptr on_report_options;

static tool_pocket_t *get_pocket (tool_id_t tool_id)
{
    uint_fast16_t idx;
    tool_pocket_t *pocket = NULL;

    if(tool_id >= 0) for(idx = 0; idx < n_pockets; idx++) {
        if(pockets[idx].tool.tool_id == tool_id) {
            pocket = &pockets[idx];
            break;
        }
    }

    return pocket;
}

static tool_table_entry_t *getTool (tool_id_t tool_id)
{
    static tool_table_entry_t tool = {0};

    tool_pocket_t *pocket;
    if((pocket = get_pocket(tool_id)) && (!settings.macro_atc_flags.random_toolchanger || pocket->pocket_id != -1)) {
        tool.data = &pocket->tool;
        tool.pocket = pocket->pocket_id;
        tool.name = pocket->name;
    } else
        tool.data = NULL;

    return &tool;
}

static tool_table_entry_t *getToolByIdx (uint32_t idx)
{
    static tool_table_entry_t tool = {0};

    tool_pocket_t *pocket = idx < n_pockets ? &pockets[idx] : NULL;

    if(pocket && pocket->tool.tool_id) {
        tool.data = &pocket->tool;
        tool.pocket = pocket->pocket_id;
        tool.name = pocket->name;
    } else
        tool.data = NULL;

    return &tool;
}

static bool writeTools (tool_data_t *tool_data, bool persist)
{
    bool ok;
    tool_pocket_t *pocket;
    vfs_file_t *file;

    if((ok = !!(pocket = get_pocket(tool_data->tool_id)))) {
        if(&pocket->tool != tool_data)
            memcpy(&pocket->tool, tool_data, sizeof(tool_data_t));
    }

    if(ok && persist && (ok = !!(file = vfs_open(filename, "w")))) {

        char buf[400], tmp[20];
        uint_fast16_t idx, axis;

        for(idx = 1; idx < n_pockets; idx++) {
            if(pockets[idx].pocket_id > 0) {
                sprintf(buf, "T%d P%d ", (uint16_t)pockets[idx].tool.tool_id, (uint16_t)pockets[idx].pocket_id);
                for(axis = 0; axis < N_AXIS; axis++) {
                    if(pockets[idx].tool.offset.values[axis] != 0.0f) {
                        sprintf(tmp, "%s%-.3f ", axis_letter[axis], pockets[idx].tool.offset.values[axis]);
                        strcat(buf, tmp);
                    }
                }
                if(pockets[idx].tool.radius != 0.0f) {
                    sprintf(tmp, "D%-.3f ", pockets[idx].tool.radius * 2.0f);
                    strcat(buf, tmp);
                }
#if LATHE_UVW_OPTION
                if(pockets[idx].tool.front_angle != 0.0f) {
                    sprintf(tmp, "I%-.3f ", pockets[idx].tool.front_angle);
                    strcat(buf, tmp);
                }
                if(pockets[idx].tool.back_angle != 0.0f) {
                    sprintf(tmp, "J%-.3f ", pockets[idx].tool.back_angle);
                    strcat(buf, tmp);
                }
                if(pockets[idx].tool.orientation > 0) {
                    sprintf(tmp, "Q%d ", (uint16_t)pockets[idx].tool.orientation);
                    strcat(buf, tmp);
                }
#endif
                if(*pockets[idx].name)
                    sprintf(strchr(buf, '\0'), "; %s", pockets[idx].name);
                strcat(buf, "\n");
                vfs_write(buf, strlen(buf), 1, file);
            }
        }

        vfs_close(file);
    }

    return ok;
}

static bool clearTools (void)
{
    uint_fast8_t idx;

    for(idx = 0; idx < n_pockets; idx++) {
        pockets[idx].tool.radius = 0.0f;
#if LATHE_UVW_OPTION
        pockets[idx].tool.orientation = ToolPos_Undefined;
        pockets[idx].tool.front_angle = pockets[idx].tool.back_angle = 0.0f;
#endif
        memset(&pockets[idx].tool.offset, 0, sizeof(coord_data_t));
        if(!loaded) {
            pockets[idx].pocket_id = -1;
            pockets[idx].tool.tool_id = idx == 0 ? 0 : -1;
        }
    }

    return true;
}

static status_code_t load_tools (sys_state_t state, char *args)
{
    char c, buf[300] = "";
    uint_fast8_t n_tools = 0, idx = 0, entry = 0, cc;
    vfs_file_t *file;
    status_code_t status = Status_GcodeUnusedWords;

    args = filename;

    if((file = vfs_open(args, "r"))) {

        while(vfs_read(&c, 1, 1, file) == 1) {
            if(c == ASCII_CR || c == ASCII_LF) {
                if(*buf && *buf != ';') {
                    *buf = '\0';
                    n_tools++;
                }
            } else
                *buf = c;
        }

        if(n_tools && (n_tools + 1 > n_pockets || pockets == &pocket0)) {
            if(pockets != &pocket0)
                free(pockets);
            if((pockets = calloc(sizeof(tool_pocket_t), (n_tools + 1))))
                n_pockets = n_tools + 1;
            else
                n_pockets = 1;
        }

        n_tools = 0;

        if(n_pockets > 1) {

            vfs_seek(file, 0);
            memset(pockets, 0, n_pockets * sizeof(tool_pocket_t));

            while(vfs_read(&c, 1, 1, file) == 1) {

                if(c == ASCII_CR || c == ASCII_LF) {

                    buf[idx] = '\0';

                    if(!(*buf == '\0' || *buf == ';')) {

                       char *param = strtok(buf, " ");
                       tool_pocket_t pocket = { .pocket_id = -1, .tool.tool_id = -1 };

                       status = Status_OK;

                       while(param && status == Status_OK) {

                           cc = 1;

                           switch(CAPS(*param)) {

                               case 'T':
                                   {
                                       uint32_t tool_id;
                                       if((status = read_uint(param, &cc, &tool_id)) == Status_OK)
                                           pocket.tool.tool_id = (tool_id_t)tool_id;
                                   }
                                   break;

                               case 'P':
                                   {
                                       uint32_t pocket_id;
                                       if((status = read_uint(param, &cc, &pocket_id)) == Status_OK) {
                                           if(pocket_id > 0 && pocket_id <= 1000)
                                               pocket.pocket_id = (pocket_id_t)pocket_id;
                                           else
                                               status = Status_GcodeValueOutOfRange;
                                       }
                                   }
                                   break;

                               case 'X':
                                   if(!read_float(param, &cc, &pocket.tool.offset.values[X_AXIS]))
                                       status = Status_GcodeValueOutOfRange;
                                   break;

                               case 'Y':
                                   if(!read_float(param, &cc, &pocket.tool.offset.values[Y_AXIS]))
                                       status = Status_GcodeValueOutOfRange;
                                   break;

                               case 'Z':
                                   if(!read_float(param, &cc, &pocket.tool.offset.values[Z_AXIS]))
                                       status = Status_GcodeValueOutOfRange;
                                   break;
#ifdef A_AXIS
                               case 'A':
                                   if(!read_float(param, &cc, &pocket.tool.offset.values[A_AXIS]))
                                       status = Status_GcodeValueOutOfRange;
                                   break;
#endif
#ifdef B_AXIS
                               case 'B':
                                   if(!read_float(param, &cc, &pocket.tool.offset.values[B_AXIS]))
                                       status = Status_GcodeValueOutOfRange;
                                   break;
#endif
#ifdef C_AXIS
                               case 'C':
                                   if(!read_float(param, &cc, &pocket.tool.offset.values[C_AXIS]))
                                       status = Status_GcodeValueOutOfRange;
                                   break;
#endif
#ifdef U_AXIS
                               case 'U':
                                   if(!read_float(param, &cc, &pocket.tool.offset.values[U_AXIS]))
                                       status = Status_GcodeValueOutOfRange;
                                   break;
#endif
#ifdef V_AXIS
                               case 'V':
                                   if(!read_float(param, &cc, &pocket.tool.offset.values[V_AXIS]))
                                       status = Status_GcodeValueOutOfRange;
                                   break;
#endif
                               case 'D':
                                   if(!read_float(param, &cc, &pocket.tool.radius))
                                       status = Status_GcodeValueOutOfRange;
                                   else
                                       pocket.tool.radius /= 2.0f;
                                   break;
#if LATHE_UVW_OPTION

                               case 'I':
                                   if(!read_float(param, &cc, &pocket.tool.front_angle))
                                       status = Status_GcodeValueOutOfRange;
                                   break;

                               case 'J':
                                   if(!read_float(param, &cc, &pocket.tool.back_angle))
                                       status = Status_GcodeValueOutOfRange;
                                   break;

                               case 'Q':
                                   {
                                       uint32_t orientation;
                                       if((status = read_uint(param, &cc, &orientation)) == Status_OK) {
                                           if(orientation <= 9)
                                               pocket.tool.orientation = (tool_orientation_t)orientation;
                                           else
                                               status = Status_GcodeValueOutOfRange;
                                       }
                                   }
#endif
                               case ';':
                                   strncpy(pocket.name, param + 1, sizeof(pocket.name) - 1);
                                   while((param = strtok(NULL, " "))) {
                                       if(strlen(pocket.name) + strlen(param) <= sizeof(pocket.name) - 2) {
                                           if(*pocket.name)
                                               strcat(pocket.name, " ");
                                           strcat(pocket.name, param);
                                       } else
                                           continue;

                                   }
                                   while((param = strchr(pocket.name, '|'))) // make safe for reporting
                                       *param = '%';
                                   break;
                           }

                           param = strtok(NULL, " ");
                       }

                       if(status == Status_OK && pocket.tool.tool_id >= 0 && pocket.pocket_id >= 0) {

                           if(settings.macro_atc_flags.random_toolchanger) {
                               entry = pocket.pocket_id;
                           } else
                               entry++;

                           if(entry < n_pockets) {
                               n_tools++;
                               memcpy(&pockets[entry], &pocket, sizeof(tool_pocket_t));
                           }
                       }
                    }

                    idx = 0;

                } else if(idx < sizeof(buf))
                    buf[idx++] = c;
            }
        } else {
            // n_tools > 0: not enough memory for tool table - raise alarm?
            pockets = &pocket0;
        }

        loaded = n_tools > 0;

        vfs_close(file);
    }

    grbl.tool_table.n_tools = loaded ? n_pockets : 0;

    return status == Status_OK ? Status_OK : Status_FileReadError;
}

static void try_load_tools (void *data)
{
    vfs_stat_t st;

    if(vfs_stat(filename, &st) == 0)
        load_tools(state_get(), filename);
}

static void onMount (const char *path, const vfs_t *fs, vfs_st_mode_t mode)
{
    if(on_vfs_mount)
        on_vfs_mount(path, fs, mode);

    if(sys.driver_started)
        try_load_tools(NULL);
    else
        task_run_on_startup(try_load_tools, NULL);
}

static status_code_t reloadTools (void)
{
    return load_tools(state_get(), filename);
}

static void onToolSelect (tool_data_t *tool, bool next)
{
    if(!next)
        current_tool = tool->tool_id;

    if(tool_select)
        tool_select(tool, next);
}

static void onToolChanged (tool_data_t *tool)
{
    if(settings.macro_atc_flags.random_toolchanger) {

        tool_pocket_t *from, *to;

        if((from = get_pocket(tool->tool_id)) && (to = get_pocket(current_tool))) {
            to->pocket_id = from->pocket_id;
            from->pocket_id = -1; // ??
            writeTools(&to->tool, true);
        }
    }

    current_tool = tool->tool_id;

    if(on_tool_changed)
        on_tool_changed(tool);
}

static void onReportOptions (bool newopt)
{
    on_report_options(newopt);

    if(!newopt)
        report_plugin("Tool table", "0.04");
}

void tooltable_init (void)
{
    static const sys_command_t tt_command_list[] = {
        { "TTLOAD", load_tools, { .noargs = On }, { .str = "(re)load tool table" } }
     };

    static sys_commands_t tt_commands = {
        .n_commands = sizeof(tt_command_list) / sizeof(sys_command_t),
        .commands = tt_command_list
    };

    on_vfs_mount = vfs.on_mount;
    vfs.on_mount = onMount;

    tool_select = hal.tool.select;
    hal.tool.select = onToolSelect;

    on_tool_changed = grbl.on_tool_changed;
    grbl.on_tool_changed = onToolChanged;

    on_report_options = grbl.on_report_options;
    grbl.on_report_options = onReportOptions;

    grbl.tool_table.n_tools = 1;
    grbl.tool_table.get_tool = getTool;
    grbl.tool_table.set_tool = writeTools;
    grbl.tool_table.get_tool_by_idx = getToolByIdx;
    grbl.tool_table.clear = clearTools;
    grbl.tool_table.reload = reloadTools;

    system_register_commands(&tt_commands);

    clearTools();

#if SDCARD_ENABLE
    sdcard_early_mount();
#endif
}

#endif // TOOLTABLE_ENABLE
