// Full-featured viewer using GLFW + ImGui when available.
// Integrates Simulation, draws top-down world, obstacles, path and the quad.

#include <stdio.h>
#include <vector>
#include <chrono>
#include <Eigen/Dense>

#include "simulation.hpp"
#include "environment.hpp"

// Conditional includes so the project can build even if GLFW/ImGui are not installed
#if defined(__has_include)
// Prefer including glad first (if available) and prevent GLFW from
// pulling in the system OpenGL headers by defining GLFW_INCLUDE_NONE.
// This avoids conflicts when using glad from vcpkg.
#  if __has_include(<glad/glad.h>)
#    include <glad/glad.h>
#    define HAS_GL 1
#    define HAS_GLAD 1
#  endif
#  if __has_include(<GLFW/glfw3.h>)
#    if !defined(GLFW_INCLUDE_NONE)
#      define GLFW_INCLUDE_NONE
#    endif
#    include <GLFW/glfw3.h>
#    define HAS_GLFW 1
#  endif
#  if __has_include("imgui.h")
#    include "imgui.h"
#    include "imgui_impl_glfw.h"
#    include "imgui_impl_opengl3.h"
#    define HAS_IMGUI 1
#  endif
#endif

#if defined(HAS_GLFW) && defined(HAS_IMGUI) && defined(HAS_GLAD)

// simple 2D transform: world (x,y) -> screen
static ImVec2 worldToScreen(const Eigen::Vector3d& p, float originX, float originY, float scale) {
    return ImVec2(originX + static_cast<float>(p.x()) * scale, originY - static_cast<float>(p.y()) * scale);
}

int main() {
    // 1. GLFW init
    if (!glfwInit()) {
        printf("Failed to init GLFW\n");
        return -1;
    }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

    GLFWwindow* window = glfwCreateWindow(1280, 720, "QuadrotorSim Viewer", NULL, NULL);
    if (!window) {
        printf("Failed to create GLFW window\n");
        glfwTerminate();
        return -1;
    }
    glfwMakeContextCurrent(window);
    // Initialize GL function loader (glad) after making the context current.
#if defined(HAS_GLAD)
    if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress)) {
        printf("Failed to initialize GLAD\n");
        glfwDestroyWindow(window);
        glfwTerminate();
        return -1;
    }
#endif
    glfwSwapInterval(1); // vsync

    // 2. ImGui init
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO(); (void)io;
    ImGui::StyleColorsDark();
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 130");

    // 3. Simulation
    Simulation sim;
    sim.planPath();

    auto lastTime = std::chrono::high_resolution_clock::now();

    // 4. main loop
    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();

        // dt
        auto now = std::chrono::high_resolution_clock::now();
        double dt = std::chrono::duration<double>(now - lastTime).count();
        lastTime = now;

        // step sim
        sim.step(dt);

        // start imgui
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        // left panel
        ImGui::Begin("Controls");
        Eigen::Vector3d pos = sim.position();
        ImGui::Text("Quad pos: (%.2f, %.2f, %.2f)", pos.x(), pos.y(), pos.z());

        static float goal[3] = {6.0f, 2.0f, 1.5f};
        if (ImGui::InputFloat3("Goal", goal)) {
            QuadState g;
            g.px = goal[0]; g.py = goal[1]; g.pz = goal[2];
            sim.setGoal(g);
            sim.planPath();
        }
        if (ImGui::Button("Replan")) {
            sim.planPath();
        }

        // Obstacle radius sliders (one per obstacle)
        const auto& obs = sim.env().obstacles();
        static std::vector<float> obs_radii;
        if (obs_radii.size() != obs.size()) {
            obs_radii.resize(obs.size());
            for (size_t i = 0; i < obs.size(); ++i) obs_radii[i] = static_cast<float>(obs[i].r);
        }
        for (size_t i = 0; i < obs.size(); ++i) {
            char label[64];
            snprintf(label, sizeof(label), "Obs%zu radius", i+1);
            if (ImGui::SliderFloat(label, &obs_radii[i], 0.1f, 2.0f)) {
                sim.env().updateObstacle(i, static_cast<double>(obs_radii[i]));
                sim.planPath();
            }
        }

        // Show collisions checkbox
        static bool showCollisions = false;
        ImGui::Checkbox("Show collisions", &showCollisions);

        // Reset quad to start
        if (ImGui::Button("Reset quad to start")) {
            sim.reset();
        }
        ImGui::End();

        // drawing area
        ImGui::Begin("World");
        ImVec2 canvas_p0 = ImGui::GetCursorScreenPos();            // top-left
        ImVec2 canvas_sz = ImGui::GetContentRegionAvail();
        if (canvas_sz.x < 50) canvas_sz.x = 50;
        if (canvas_sz.y < 50) canvas_sz.y = 50;
        ImVec2 canvas_p1 = ImVec2(canvas_p0.x + canvas_sz.x, canvas_p0.y + canvas_sz.y);

        // background
        ImDrawList* draw_list = ImGui::GetWindowDrawList();
        draw_list->AddRectFilled(canvas_p0, canvas_p1, IM_COL32(50, 50, 50, 255));
        draw_list->AddRect(canvas_p0, canvas_p1, IM_COL32(255, 255, 255, 255));

        float scale = 50.0f;  // 1 m = 50 px
        float originX = canvas_p0.x + 50;
        float originY = canvas_p1.y - 50;

        // draw obstacles (top-down x-y)
        const auto& obstacles = sim.env().obstacles();
        for (const auto& o : obstacles) {
            ImVec2 c = worldToScreen(Eigen::Vector3d(o.x, o.y, o.z), originX, originY, scale);
            draw_list->AddCircle(c, static_cast<float>(o.r) * scale, IM_COL32(255, 0, 0, 255), 32, 2.0f);
        }

        // draw path
        const auto& wps = sim.waypoints();
        for (size_t i = 1; i < wps.size(); ++i) {
            ImVec2 a = worldToScreen(Eigen::Vector3d(wps[i-1].x, wps[i-1].y, wps[i-1].z), originX, originY, scale);
            ImVec2 b = worldToScreen(Eigen::Vector3d(wps[i].x, wps[i].y, wps[i].z), originX, originY, scale);
            draw_list->AddLine(a, b, IM_COL32(0, 255, 0, 255), 2.0f);
        }

        // If requested, sample along the path and draw collision points
        if (showCollisions) {
            const int samplesPerSegment = 12;
            for (size_t i = 1; i < wps.size(); ++i) {
                Eigen::Vector3d p1(wps[i-1].x, wps[i-1].y, wps[i-1].z);
                Eigen::Vector3d p2(wps[i].x, wps[i].y, wps[i].z);
                for (int s = 0; s <= samplesPerSegment; ++s) {
                    double t = static_cast<double>(s) / samplesPerSegment;
                    Eigen::Vector3d p = (1.0 - t) * p1 + t * p2;
                    if (sim.env().isCollision(p.x(), p.y(), p.z())) {
                        ImVec2 c = worldToScreen(p, originX, originY, scale);
                        draw_list->AddCircleFilled(c, 4.0f, IM_COL32(255, 64, 64, 200));
                    }
                }
            }
        }

        // draw quad
        ImVec2 q = worldToScreen(sim.position(), originX, originY, scale);
        draw_list->AddCircleFilled(q, 6.0f, IM_COL32(0, 128, 255, 255));

        ImGui::End();

        // render
        ImGui::Render();
        int display_w, display_h;
        glfwGetFramebufferSize(window, &display_w, &display_h);
        glViewport(0, 0, display_w, display_h);
        glClearColor(0.1f, 0.1f, 0.1f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        glfwSwapBuffers(window);
    }

    // cleanup
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}

#else

int main() {
    // GLFW/ImGui/OpenGL not available; provide a tiny stub so the project builds.
    printf("Viewer disabled: GLFW/ImGui/OpenGL headers not found.\n");
    printf("To enable the viewer, install GLFW and ImGui or place them under external/ and adjust include paths.\n");
    return 0;
}

#endif
