/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <stdio.h>
#include <gtk/gtk.h>
#include <dlfcn.h>

#include "../include/amr_manager_c.h"

#include <unistd.h>
#include <stdlib.h>
#include <arpa/inet.h>
#include <sys/un.h>

#define WINDOW_WIDTH 1200
#define WINDOW_HEIGHT 700

#define BUTTON_START_X 10
#define BUTTON_START_Y 10
#define BUTTON_INTERVAL_X 500
#define BUTTON_INTERVAL_Y 50

#define INPUT_TEXT_SIZE 1024


static GtkTextBuffer* init_amr_text_view;
static GtkTextBuffer* release_amr_text_view;

static void show_text(GtkTextBuffer *buffer, gchar* msg)
{
  GtkTextIter start, end;
  gtk_text_buffer_get_bounds(buffer, &start, &end);
  gtk_text_buffer_delete(buffer, &start, &end);
  gtk_text_buffer_insert(buffer, &start, msg, -1);
}

static void call_init_amr_api()
{
  gboolean result = init_amr();
  gchar* msg;
    if (result) {
        g_print("Init amr success\n");
        msg = g_strdup_printf("Init amr success");
        show_text(init_amr_text_view, msg);
    } else {
        g_print("Init amr failed\n");
        msg = g_strdup_printf("Init amr failed");
        show_text(init_amr_text_view, msg);
    }
    g_free(msg);
}

static void call_release_amr_api()
{
    gboolean result = release_amr();
    gchar* msg;
    if (result) {
        g_print("Release amr success\n");
        msg = g_strdup_printf("Release amr success");
        show_text(release_amr_text_view, msg);
    } else {
        g_print("Release amr failed\n");
        msg = g_strdup_printf("Release amr failed");
        show_text(release_amr_text_view, msg);
    }
    g_free(msg);

}

//Button
static GtkWidget* add_button(GtkWidget* fixed, gchar* label, int x, int y)
{
  GtkWidget* button = gtk_button_new_with_label(label);
  gtk_fixed_put(GTK_FIXED(fixed), button, x, y);
  return button;
}

static void add_all_button(GtkWidget *fixed)
{
  GtkWidget* button;

  button = add_button(fixed, (gchar*)"init_amr",
    BUTTON_START_X, BUTTON_START_Y);
  g_signal_connect(button, "clicked", G_CALLBACK(call_init_amr_api), NULL);

  button = add_button(fixed, (gchar*)"release_amr",
   BUTTON_START_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 1);
  g_signal_connect(button, "clicked", G_CALLBACK(call_release_amr_api), NULL);

}

//TextView
static GtkTextBuffer* add_text_view(GtkWidget* fixed, int x, int y)
{
  GtkWidget* view = gtk_text_view_new();
  GtkTextBuffer* buffer = gtk_text_view_get_buffer(GTK_TEXT_VIEW(view));
  gtk_fixed_put(GTK_FIXED(fixed), view, x, y);
  return buffer;
}

static void add_all_text_view(GtkWidget *fixed)
{
  //col one
  init_amr_text_view = add_text_view(
    fixed, BUTTON_START_X + 150, BUTTON_START_Y + 10);
  release_amr_text_view = add_text_view(
    fixed, BUTTON_START_X + 150, BUTTON_START_Y + BUTTON_INTERVAL_Y * 1 + 10);
}

static void activate(GtkApplication *app, gpointer user_data)
{
  GtkWidget *window;

  window = gtk_application_window_new(app);
  gtk_window_set_title(GTK_WINDOW(window), "Test App");
  gtk_window_set_default_size(GTK_WINDOW(window), WINDOW_WIDTH, WINDOW_HEIGHT);

  GtkWidget *fixed = gtk_fixed_new();
  gtk_container_add(GTK_CONTAINER(window), fixed);

  add_all_button(fixed);
  add_all_text_view(fixed);

  gtk_widget_show_all(window);
}

void loadlib()
{
  void* lib_handle = dlopen("out/libamr_api.so", RTLD_LAZY);

  if(!lib_handle) {
    g_print("error=%s\n",dlerror());
  }
  if(lib_handle == NULL) {
    g_print("Lib handle is null\n");
    return;
  } else {
    g_print("Open amr api so\n");
  }
}

int main(int argc, char **argv)
{
  GtkApplication *app;
  int result;

  g_print("Starting\n");
  loadlib();

  app = gtk_application_new("com.qti.test_app", G_APPLICATION_FLAGS_NONE);
  g_signal_connect(app, "activate", G_CALLBACK (activate), NULL);
  result = g_application_run(G_APPLICATION (app), argc, argv);
  g_object_unref(app);

  return result;
}