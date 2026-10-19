/**
 * ZuluControl-firmware ESP32 port
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * https://www.gnu.org/licenses/gpl-3.0.html
 **/

// Web server: the Pico build's pages and CGI routes on esp_http_server,
// the firmware upload, /rescan, and /log and /health for diagnosis.

#include "zc_http.h"

#include <cstring>
#include <string>

#include "esp_http_server.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "index_html.h"
#include "zc_diag.h"
#include "zc_ota.h"

static const char* TAG = "zc_http";

static zc::Controller* s_controller = nullptr;
static void (*s_restart)(uint32_t) = nullptr;
static std::string (*s_health)() = nullptr;
static httpd_handle_t s_server = nullptr;

#define RESCAN_ACK_TIMEOUT_MS 2000

struct StaticFile {
   const char* path;
   const char* type;
   const char* body;
};

static const StaticFile kFiles[] = {
   {"/", "text/html", index_html},
   {"/index.html", "text/html", index_html},
   {"/fw_upgrade.html", "text/html", fw_upgrade_html},
   {"/slimselect.css", "text/css", slimselect_css},
   {"/slimselect.js", "application/javascript", slimselect_js},
   {"/control.js", "application/javascript", control_js},
   {"/style.css", "text/css", style_css},
   {"/version.js", "application/javascript", version_js},
};

static std::string uri_path(const char* uri) {
   const char* q = strchr(uri, '?');
   return q ? std::string(uri, q - uri) : std::string(uri);
}

// Splits the query on & and =, without decoding, as lwIP's httpd hands
// CGI parameters to the Pico build.
static zc::HttpQuery uri_query(const char* uri) {
   zc::HttpQuery query;
   const char* q = strchr(uri, '?');
   if (!q) return query;
   std::string rest(q + 1);
   size_t start = 0;
   while (start <= rest.size()) {
      size_t end = rest.find('&', start);
      if (end == std::string::npos) end = rest.size();
      std::string pair = rest.substr(start, end - start);
      if (!pair.empty()) {
         size_t eq = pair.find('=');
         if (eq == std::string::npos) {
            query.params.emplace_back(pair, "");
         } else {
            query.params.emplace_back(pair.substr(0, eq), pair.substr(eq + 1));
         }
      }
      start = end + 1;
   }
   return query;
}

static esp_err_t send(httpd_req_t* req, int status, const char* type, const char* body, size_t length) {
   const char* line = "200 OK";
   switch (status) {
      case 200: break;
      case 400: line = "400 Bad Request"; break;
      case 404: line = "404 Not Found"; break;
      case 409: line = "409 Conflict"; break;
      case 500: line = "500 Internal Server Error"; break;
      case 503: line = "503 Service Unavailable"; break;
      case 504: line = "504 Gateway Timeout"; break;
      default: line = "500 Internal Server Error"; break;
   }
   httpd_resp_set_status(req, line);
   httpd_resp_set_type(req, type);
   httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
   return httpd_resp_send(req, body, length);
}

static esp_err_t send_error(httpd_req_t* req, int status, const char* message) {
   std::string body = std::string("{\"status\": \"error\", \"message\": \"") + message + "\"}";
   return send(req, status, "application/json", body.c_str(), body.size());
}

static esp_err_t get_handler(httpd_req_t* req) {
   std::string path = uri_path(req->uri);
   for (const auto& file : kFiles) {
      if (path == file.path) return send(req, 200, file.type, file.body, strlen(file.body));
   }

   if (path == "/log") {
      std::string text = zc_diag_log_text();
      return send(req, 200, "text/plain", text.data(), text.size());
   }

   if (path == "/health" && s_health) {
      std::string json = s_health();
      return send(req, 200, "application/json", json.data(), json.size());
   }

   if (path == "/rescan") {
      uint32_t ticket = 0;
      std::string error;
      if (!s_controller->RescanRequest(&ticket, &error)) return send_error(req, 503, error.c_str());
      zc::HttpResponse response;
      for (int waited = 0; waited < RESCAN_ACK_TIMEOUT_MS; waited += 20) {
         if (s_controller->RescanAck(ticket, &response)) {
            return send(req, response.status, response.contentType, response.body.data(), response.body.size());
         }
         vTaskDelay(pdMS_TO_TICKS(20));
      }
      return send_error(req, 504, "no rescan ack from the ZuluSCSI; its firmware may not have the WebUI rescan command");
   }

   zc::HttpResponse response;
   if (!s_controller->Http(path, uri_query(req->uri), &response)) {
      return send(req, 404, "text/plain", "Not Found", 9);
   }
   return send(req, response.status, response.contentType, response.body.data(), response.body.size());
}

static esp_err_t upgrade_handler(httpd_req_t* req) {
   ESP_LOGI(TAG, "firmware upload, %u bytes", (unsigned)req->content_len);
   if (req->content_len == 0) return send_error(req, 400, "empty upload");

   zc::FirmwareStream stream;
   zc::FirmwareSink* sink = zc_ota_http_sink();
   stream.Start(sink);
   if (stream.Failed()) return send_error(req, 409, stream.Error());

   static char buffer[4096];
   size_t remaining = req->content_len;
   while (remaining > 0) {
      int n = httpd_req_recv(req, buffer, remaining < sizeof(buffer) ? remaining : sizeof(buffer));
      if (n == HTTPD_SOCK_ERR_TIMEOUT) continue;
      if (n <= 0) {
         stream.Abort();
         ESP_LOGW(TAG, "firmware upload interrupted");
         return ESP_FAIL;
      }
      remaining -= n;
      if (!stream.Feed((const uint8_t*)buffer, n)) break;
   }
   if (stream.Failed() || !stream.Finish()) {
      ESP_LOGW(TAG, "firmware upload refused: %s", stream.Error());
      return send_error(req, 400, stream.Error());
   }

   ESP_LOGI(TAG, "firmware upload done, %u application bytes; rebooting", (unsigned)stream.Written());
   send(req, 200, "text/html", fw_upgrade_html, strlen(fw_upgrade_html));
   if (s_restart) s_restart(500);
   return ESP_OK;
}

void zc_http_start(zc::Controller* controller, void (*restart)(uint32_t delay_ms), std::string (*health)()) {
   if (s_server) return;
   s_controller = controller;
   s_restart = restart;
   s_health = health;

   httpd_config_t config = HTTPD_DEFAULT_CONFIG();
   config.uri_match_fn = httpd_uri_match_wildcard;
   config.stack_size = 8192;
   config.core_id = 0;
   config.lru_purge_enable = true;

   if (httpd_start(&s_server, &config) != ESP_OK) {
      ESP_LOGE(TAG, "web server did not start");
      s_server = nullptr;
      return;
   }
   httpd_uri_t upgrade = {};
   upgrade.uri = "/fw_upgrade.cgi";
   upgrade.method = HTTP_POST;
   upgrade.handler = upgrade_handler;
   httpd_register_uri_handler(s_server, &upgrade);

   httpd_uri_t get = {};
   get.uri = "/*";
   get.method = HTTP_GET;
   get.handler = get_handler;
   httpd_register_uri_handler(s_server, &get);
   ESP_LOGI(TAG, "web server started");
}
