#pragma once

void HDMISync_Init();
void HDMISync_RunEverySecond();
void HDMISync_AppendInformationToHTTPIndexPage(http_request_t *request, int bPreState);
void HDMISync_Shutdown();
