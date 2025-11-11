// Full-featured viewer using GLFW + ImGui when available.
// Integrates Simulation, draws top-down world, obstacles, path and the quad.

#include <stdio.h>
#include <vector>
#include <chrono>
#include <Eigen/Dense>
#include <cmath>
#include <algorithm>
#include <string>
#include <sstream>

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

// Project a 3D world point to 2D canvas coordinates using a 4x4 VP matrix.
// Returns a pair: <visible, screen pos>. If the point is behind the camera or outside the
// clip volume, visible will be false.
static std::pair<bool, ImVec2> projectWorldToScreen(const Eigen::Vector3f& p, const Eigen::Matrix4f& vp,
                                                    const ImVec2& canvas_p0, const ImVec2& canvas_sz) {
    Eigen::Vector4f v(p.x(), p.y(), p.z(), 1.0f);
    Eigen::Vector4f clip = vp * v;
    // perspective divide
    if (clip.w() == 0.0f) return {false, ImVec2(0,0)};
    float ndc_x = clip.x() / clip.w();
    float ndc_y = clip.y() / clip.w();
    float ndc_z = clip.z() / clip.w();

    // simple frustum culling in NDC space
    if (ndc_x < -1.0f || ndc_x > 1.0f || ndc_y < -1.0f || ndc_y > 1.0f || ndc_z < -1.0f || ndc_z > 1.0f) {
        return {false, ImVec2(0,0)};
    }

    // Convert NDC [-1,1] to canvas coordinates (ImGui origin at top-left)
    float sx = (ndc_x * 0.5f + 0.5f) * canvas_sz.x;
    // NDC y = +1 is top, so invert to map to ImGui Y
    float sy = (1.0f - (ndc_y * 0.5f + 0.5f)) * canvas_sz.y;
    ImVec2 screen(canvas_p0.x + sx, canvas_p0.y + sy);
    return {true, screen};
}

// Build a right-handed perspective projection matrix (matching OpenGL NDC convention)
static Eigen::Matrix4f makePerspective(float fovDeg, float aspect, float znear, float zfar) {
    const float PI_F = 3.14159265358979323846f;
    float rad = fovDeg * (PI_F / 180.0f);
    float f = 1.0f / tanf(rad * 0.5f);
    Eigen::Matrix4f m = Eigen::Matrix4f::Zero();
    m(0,0) = f / aspect;
    m(1,1) = f;
    m(2,2) = (zfar + znear) / (znear - zfar);
    m(2,3) = (2.0f * zfar * znear) / (znear - zfar);
    m(3,2) = -1.0f;
    return m;
}

// Build a right-handed lookAt view matrix (OpenGL style)
static Eigen::Matrix4f makeLookAt(const Eigen::Vector3f& eye, const Eigen::Vector3f& center, const Eigen::Vector3f& up) {
    Eigen::Vector3f f = (center - eye).normalized();
    Eigen::Vector3f s = f.cross(up).normalized();
    Eigen::Vector3f u = s.cross(f);

    Eigen::Matrix4f m = Eigen::Matrix4f::Identity();
    m(0,0) = s.x(); m(0,1) = s.y(); m(0,2) = s.z();
    m(1,0) = u.x(); m(1,1) = u.y(); m(1,2) = u.z();
    m(2,0) = -f.x(); m(2,1) = -f.y(); m(2,2) = -f.z();
    m(0,3) = -s.dot(eye);
    m(1,3) = -u.dot(eye);
    m(2,3) = f.dot(eye);
    return m;
}

// Minimal shader helpers
static GLuint compileShader(GLenum type, const char* src) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, NULL);
    glCompileShader(s);
    GLint ok = GL_FALSE;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (ok == GL_FALSE) {
        GLint len = 0; glGetShaderiv(s, GL_INFO_LOG_LENGTH, &len);
        std::string log(len, '\0');
        glGetShaderInfoLog(s, len, NULL, &log[0]);
        fprintf(stderr, "Shader compile error: %s\n", log.c_str());
        glDeleteShader(s);
        return 0;
    }
    return s;
}

static GLuint linkProgram(GLuint vs, GLuint fs) {
    GLuint p = glCreateProgram();
    glAttachShader(p, vs);
    glAttachShader(p, fs);
    glLinkProgram(p);
    GLint ok = GL_FALSE;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (ok == GL_FALSE) {
        GLint len = 0; glGetProgramiv(p, GL_INFO_LOG_LENGTH, &len);
        std::string log(len, '\0');
        glGetProgramInfoLog(p, len, NULL, &log[0]);
        fprintf(stderr, "Program link error: %s\n", log.c_str());
        glDeleteProgram(p);
        return 0;
    }
    return p;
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

    // ---- Minimal GL resources for 3D drawing ----
    // simple shader: transforms a vec3 by uMVP, and uses uColor; point size controlled by uPointSize
    const char* vs_src = R"glsl(#version 330 core
layout(location = 0) in vec3 aPos;
uniform mat4 uMVP;
uniform float uPointSize;
void main() {
    gl_Position = uMVP * vec4(aPos, 1.0);
    gl_PointSize = uPointSize;
}
)glsl";

    const char* fs_src = R"glsl(#version 330 core
uniform vec4 uColor;
out vec4 FragColor;
void main() {
    FragColor = uColor;
}
)glsl";

    GLuint vs = compileShader(GL_VERTEX_SHADER, vs_src);
    GLuint fs = compileShader(GL_FRAGMENT_SHADER, fs_src);
    GLuint lineProgram = 0;
    if (vs && fs) lineProgram = linkProgram(vs, fs);
    if (vs) glDeleteShader(vs);
    if (fs) glDeleteShader(fs);

    GLint loc_uMVP = -1, loc_uColor = -1, loc_uPointSize = -1;
    if (lineProgram) {
        loc_uMVP = glGetUniformLocation(lineProgram, "uMVP");
        loc_uColor = glGetUniformLocation(lineProgram, "uColor");
        loc_uPointSize = glGetUniformLocation(lineProgram, "uPointSize");
    }

    GLuint vaoPath = 0, vboPath = 0;
    glGenVertexArrays(1, &vaoPath);
    glGenBuffers(1, &vboPath);
    glBindVertexArray(vaoPath);
    glBindBuffer(GL_ARRAY_BUFFER, vboPath);
    glBufferData(GL_ARRAY_BUFFER, 0, NULL, GL_DYNAMIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
    glBindVertexArray(0);

    GLuint vaoPoints = 0, vboPoints = 0;
    glGenVertexArrays(1, &vaoPoints);
    glGenBuffers(1, &vboPoints);
    glBindVertexArray(vaoPoints);
    glBindBuffer(GL_ARRAY_BUFFER, vboPoints);
    glBufferData(GL_ARRAY_BUFFER, 0, NULL, GL_DYNAMIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
    glBindVertexArray(0);

    // enable program point size (so gl_PointSize in VS works) and depth testing
    glEnable(GL_PROGRAM_POINT_SIZE);
    glEnable(GL_DEPTH_TEST);

    // 3. Simulation
    // orbit camera state (yaw,pitch,radius) - will be updated by mouse during the main loop
    float yaw = -0.78539816339f;   // -45 degrees
    float pitch = 0.4f;            // ~23 degrees
    float radius = 12.0f;
    const float pitchLimit = 1.49f;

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
        // Use sliders so the user can click-drag to adjust the goal interactively
        if (ImGui::SliderFloat3("Goal", goal, -10.0f, 10.0f)) {
            QuadState g;
            g.px = goal[0]; g.py = goal[1]; g.pz = goal[2];
            sim.setGoal(g);
            sim.planPath();
        }
        if (ImGui::Button("Replan")) {
            sim.planPath();
        }

        // Obstacle controls (position + radius) - one group per obstacle
        const auto& obs = sim.env().obstacles();
        static std::vector<float> obs_radii;
        // flat array: x,y,z,x,y,z,...
        static std::vector<float> obs_positions;
        if (obs_radii.size() != obs.size() || obs_positions.size() != obs.size() * 3) {
            obs_radii.resize(obs.size());
            obs_positions.resize(obs.size() * 3);
            for (size_t i = 0; i < obs.size(); ++i) {
                obs_radii[i] = static_cast<float>(obs[i].r);
                obs_positions[i*3 + 0] = static_cast<float>(obs[i].x);
                obs_positions[i*3 + 1] = static_cast<float>(obs[i].y);
                obs_positions[i*3 + 2] = static_cast<float>(obs[i].z);
            }
        }

        int removedIdx = -1;
        for (size_t i = 0; i < obs.size(); ++i) {
            char header[64];
            snprintf(header, sizeof(header), "Obstacle %zu", i+1);
            if (ImGui::TreeNode(header)) {
                float* posPtr = &obs_positions[i*3];
                // Use a unique label per obstacle so ImGui ids don't collide
                char posLabel[64];
                snprintf(posLabel, sizeof(posLabel), "Position##%zu", i);
                if (ImGui::SliderFloat3(posLabel, posPtr, -10.0f, 10.0f)) {
                    sim.env().updateObstaclePosition(i, static_cast<double>(posPtr[0]), static_cast<double>(posPtr[1]), static_cast<double>(posPtr[2]));
                    sim.planPath();
                }

                char rlabel[64];
                snprintf(rlabel, sizeof(rlabel), "Radius##%zu", i);
                if (ImGui::SliderFloat(rlabel, &obs_radii[i], 0.05f, 5.0f)) {
                    sim.env().updateObstacle(i, static_cast<double>(obs_radii[i]));
                    sim.planPath();
                }

                ImGui::SameLine();
                if (ImGui::Button("Remove")) {
                    removedIdx = static_cast<int>(i);
                }

                ImGui::TreePop();
            }
        }

        if (removedIdx >= 0) {
            sim.env().removeObstacle(static_cast<std::size_t>(removedIdx));
            sim.planPath();
        }

        if (ImGui::Button("Add Obstacle")) {
            // Add a default obstacle in front of the scene
            sim.env().addObstacle(3.0, 1.5, 1.0, 0.5);
            sim.planPath();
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
    ImGui::Begin("World", NULL, ImGuiWindowFlags_NoBackground);
        ImVec2 canvas_p0 = ImGui::GetCursorScreenPos();            // top-left
        ImVec2 canvas_sz = ImGui::GetContentRegionAvail();
        if (canvas_sz.x < 50) canvas_sz.x = 50;
        if (canvas_sz.y < 50) canvas_sz.y = 50;
        ImVec2 canvas_p1 = ImVec2(canvas_p0.x + canvas_sz.x, canvas_p0.y + canvas_sz.y);

    // We'll render the background and 3D scene into the canvas region using OpenGL.
    // Draw a solid black background for the world canvas (window uses NoBackground so
    // it would otherwise appear transparent). Use the window draw list while the
    // window is active so the rect becomes part of ImGui's draw data.
    ImDrawList* draw_list = ImGui::GetWindowDrawList();

        // Orbit camera interaction: right-mouse drag to yaw/pitch, mouse wheel to zoom (when over canvas)
        ImGuiIO& io = ImGui::GetIO();
        bool rightDown = io.MouseDown[1];
        bool mouseOverCanvas = (io.MousePos.x >= canvas_p0.x && io.MousePos.x <= canvas_p1.x && io.MousePos.y >= canvas_p0.y && io.MousePos.y <= canvas_p1.y);
        if (mouseOverCanvas) {
            // drag to orbit
            if (rightDown) {
                const float sens = 0.01f; // radians per pixel
                yaw += io.MouseDelta.x * sens;
                pitch += -io.MouseDelta.y * sens;
                // clamp pitch to avoid gimbal flip
                pitch = std::max(-pitchLimit, std::min(pitchLimit, pitch));
            }
            // wheel to zoom
            if (io.MouseWheel != 0.0f) {
                radius -= io.MouseWheel * 2.0f; // zoom speed
                radius = std::max(2.0f, std::min(100.0f, radius));
            }
        }

        // compute camera position in world coordinates (orbiting around camTarget)
        Eigen::Vector3f camTarget(3.0f, 1.5f, 1.5f);
        Eigen::Vector3f camOffset(
            radius * cosf(pitch) * cosf(yaw),
            radius * cosf(pitch) * sinf(yaw),
            radius * sinf(pitch)
        );
        Eigen::Vector3f camPosWorld = camTarget + camOffset;

        // We'll render the 3D scene into the canvas area via OpenGL after ImGui prepares its draw data.

        ImGui::End();

        // render
        ImGui::Render();
        int display_w, display_h;
        glfwGetFramebufferSize(window, &display_w, &display_h);

        // Render 3D scene into the canvas rectangle (convert ImGui coords to framebuffer coords)
        int canvas_x = static_cast<int>(canvas_p0.x);
        int canvas_y = display_h - static_cast<int>(canvas_p0.y + canvas_sz.y);
        int canvas_w = static_cast<int>(canvas_sz.x);
        int canvas_h = static_cast<int>(canvas_sz.y);
        if (canvas_w <= 0 || canvas_h <= 0) {
            // fallback to full window
            canvas_x = 0; canvas_y = 0; canvas_w = display_w; canvas_h = display_h;
        }

        // Clear the full framebuffer first to avoid ghosting when UI windows move.
        // Previously we only cleared the canvas region which left pixels behind when the
        // ImGui window moved, producing "trails". Clearing the full buffer each frame
        // ensures old frames aren't preserved.
        glViewport(0, 0, display_w, display_h);
        glClearColor(0.1f, 0.1f, 0.1f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        // Now restrict rendering to the canvas region and clear depth only so the 3D scene
        // depth buffer is fresh for this area.
        glEnable(GL_SCISSOR_TEST);
        glViewport(canvas_x, canvas_y, canvas_w, canvas_h);
    glScissor(canvas_x, canvas_y, canvas_w, canvas_h);
    // Clear the canvas region color to solid black and clear its depth so the
    // 3D scene renders on a black background without overlaying ImGui draw lists.
    glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    // restore the global clear color used for full framebuffer clears (optional)
    glClearColor(0.1f, 0.1f, 0.1f, 1.0f);

    // Ensure correct depth state for 3D rendering. Some libraries (ImGui backends)
    // temporarily change GL state; make the depth test and writes explicit here so
    // geometry is occluded correctly according to camera depth.
    // Use standard GL depth ordering: near < far (smaller depth = closer), so
    // use GL_LESS and clear depth to 1.0. Also ensure depth range is default.
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);     // standard: pass fragments that are closer
    glDepthMask(GL_TRUE);     // enable depth writes
    glDepthRange(0.0, 1.0);
    glClearDepth(1.0);
    // Disable blending for opaque 3D primitives; ImGui will re-enable blending for UI.
    glDisable(GL_BLEND);

        // Build camera/projection matching the canvas aspect
        float fov = 45.0f;
        float aspect_canvas = (canvas_w > 0 && canvas_h > 0) ? (static_cast<float>(canvas_w) / static_cast<float>(canvas_h)) : 4.0f/3.0f;
        Eigen::Matrix4f projGL = makePerspective(fov, aspect_canvas, 0.1f, 100.0f);
    // Use the orbit camera position computed from mouse input
    Eigen::Vector3f camUp(0.0f, 0.0f, 1.0f);
    Eigen::Matrix4f viewGL = makeLookAt(camPosWorld, camTarget, camUp);
        Eigen::Matrix4f mvp = projGL * viewGL;

        // Draw screen-space outlines for obstacles (black borders). We compute the
        // projected screen radius by projecting a point offset along the camera's
        // right vector so the border size matches the obstacle's apparent size.
        {
            ImDrawList* fg = ImGui::GetForegroundDrawList();
            // camera basis for computing a right-direction offset in world space
            Eigen::Vector3f fwd = (camTarget - camPosWorld).normalized();
            Eigen::Vector3f right = fwd.cross(camUp).normalized();
            const auto& obs_overlay = sim.env().obstacles();
            for (const auto& o : obs_overlay) {
                Eigen::Vector3f center(static_cast<float>(o.x), static_cast<float>(o.y), static_cast<float>(o.z));
                auto pr = projectWorldToScreen(center, mvp, canvas_p0, canvas_sz);
                if (!pr.first) continue;
                Eigen::Vector3f rightPt = center + right * static_cast<float>(o.r);
                auto pr2 = projectWorldToScreen(rightPt, mvp, canvas_p0, canvas_sz);
                float rpx = 6.0f;
                if (pr2.first) rpx = std::max(4.0f, fabs(pr2.second.x - pr.second.x));
                // Draw a black circle outline centered on the projected obstacle
                fg->AddCircle(pr.second, rpx, IM_COL32(0,0,0,255), 32, 2.5f);
            }
        }

        // Draw path as GL_LINE_STRIP
        const auto& wps_draw = sim.waypoints();
        std::vector<float> pathVerts;
        pathVerts.reserve(wps_draw.size() * 3);
        for (const auto& wp : wps_draw) {
            pathVerts.push_back(static_cast<float>(wp.x));
            pathVerts.push_back(static_cast<float>(wp.y));
            pathVerts.push_back(static_cast<float>(wp.z));
        }
        if (!pathVerts.empty() && lineProgram) {
            glBindBuffer(GL_ARRAY_BUFFER, vboPath);
            glBufferData(GL_ARRAY_BUFFER, pathVerts.size() * sizeof(float), pathVerts.data(), GL_DYNAMIC_DRAW);
            glUseProgram(lineProgram);
            glUniformMatrix4fv(loc_uMVP, 1, GL_FALSE, mvp.data());
            // draw the path as an opaque green line and ensure depth writes are enabled
            glUniform4f(loc_uColor, 0.0f, 1.0f, 0.0f, 1.0f);
            // small point size uniform (not used by lines but keeps shader state sane)
            if (loc_uPointSize >= 0) glUniform1f(loc_uPointSize, 1.0f);
            glBindVertexArray(vaoPath);
            // make sure depth testing and depth writes are enabled so the line writes into
            // the depth buffer and correctly occludes/occluded by other geometry
            glEnable(GL_DEPTH_TEST);
            glDepthMask(GL_TRUE);
            glDrawArrays(GL_LINE_STRIP, 0, static_cast<GLsizei>(pathVerts.size() / 3));
        }

        // Draw obstacles as GL_POINTS (size ~ radius)
        const auto& obstacles_draw = sim.env().obstacles();
        for (const auto& o : obstacles_draw) {
            float pos[3] = {static_cast<float>(o.x), static_cast<float>(o.y), static_cast<float>(o.z)};
            glBindBuffer(GL_ARRAY_BUFFER, vboPoints);
            glBufferData(GL_ARRAY_BUFFER, sizeof(pos), pos, GL_DYNAMIC_DRAW);
            glUseProgram(lineProgram);
            glUniformMatrix4fv(loc_uMVP, 1, GL_FALSE, mvp.data());
            glUniform4f(loc_uColor, 1.0f, 0.0f, 0.0f, 1.0f);
            // scale point size so small radii are visible; adjust if needed
            float pointSize = static_cast<float>(o.r) * 50.0f;
            glUniform1f(loc_uPointSize, pointSize);
            glBindVertexArray(vaoPoints);
            // ensure obstacles also participate in depth testing/writes
            glEnable(GL_DEPTH_TEST);
            glDepthMask(GL_TRUE);
            glDrawArrays(GL_POINTS, 0, 1);
        }

        // Draw quad as a blue point
        {
            Eigen::Vector3d qp = sim.position();
            float posq[3] = {static_cast<float>(qp.x()), static_cast<float>(qp.y()), static_cast<float>(qp.z())};
            glBindBuffer(GL_ARRAY_BUFFER, vboPoints);
            glBufferData(GL_ARRAY_BUFFER, sizeof(posq), posq, GL_DYNAMIC_DRAW);
            glUseProgram(lineProgram);
            glUniformMatrix4fv(loc_uMVP, 1, GL_FALSE, mvp.data());
            glUniform4f(loc_uColor, 0.0f, 0.5f, 1.0f, 1.0f);
            glUniform1f(loc_uPointSize, 12.0f);
            glBindVertexArray(vaoPoints);
            // ensure quad marker writes depth
            glEnable(GL_DEPTH_TEST);
            glDepthMask(GL_TRUE);
            glDrawArrays(GL_POINTS, 0, 1);
        }

        // If requested, draw collision samples as small red points
        if (showCollisions) {
            const int samplesPerSegment = 12;
            for (size_t i = 1; i < wps_draw.size(); ++i) {
                Eigen::Vector3d p1(wps_draw[i-1].x, wps_draw[i-1].y, wps_draw[i-1].z);
                Eigen::Vector3d p2(wps_draw[i].x, wps_draw[i].y, wps_draw[i].z);
                for (int s = 0; s <= samplesPerSegment; ++s) {
                    double t = static_cast<double>(s) / samplesPerSegment;
                    Eigen::Vector3d pd = (1.0 - t) * p1 + t * p2;
                    if (sim.env().isCollision(pd.x(), pd.y(), pd.z())) {
                        float posc[3] = {static_cast<float>(pd.x()), static_cast<float>(pd.y()), static_cast<float>(pd.z())};
                        glBindBuffer(GL_ARRAY_BUFFER, vboPoints);
                        glBufferData(GL_ARRAY_BUFFER, sizeof(posc), posc, GL_DYNAMIC_DRAW);
                        glUseProgram(lineProgram);
                        glUniformMatrix4fv(loc_uMVP, 1, GL_FALSE, mvp.data());
                        glUniform4f(loc_uColor, 1.0f, 0.25f, 0.25f, 1.0f);
                        glUniform1f(loc_uPointSize, 6.0f);
                        glBindVertexArray(vaoPoints);
                            // ensure collision sample points write depth
                            glEnable(GL_DEPTH_TEST);
                            glDepthMask(GL_TRUE);
                            glDrawArrays(GL_POINTS, 0, 1);
                    }
                }
            }
        }

        // Restore full framebuffer viewport and disable scissor so ImGui renders on top
        glDisable(GL_SCISSOR_TEST);
        glViewport(0, 0, display_w, display_h);

        // Now let ImGui render its UI (which will be overlaid on top of the canvas)
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        glfwSwapBuffers(window);
    }

    // cleanup GL objects we created
    if (vboPath) glDeleteBuffers(1, &vboPath);
    if (vaoPath) glDeleteVertexArrays(1, &vaoPath);
    if (vboPoints) glDeleteBuffers(1, &vboPoints);
    if (vaoPoints) glDeleteVertexArrays(1, &vaoPoints);
    if (lineProgram) glDeleteProgram(lineProgram);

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
