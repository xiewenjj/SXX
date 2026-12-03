#include "studio_app.hpp"

int WINAPI WinMain(HINSTANCE hInstance, HINSTANCE /*hPrevInstance*/, LPSTR /*lpCmdLine*/, int nCmdShow) {
    NexusArmCppApp app;
    return app.run(hInstance, nCmdShow);
}
