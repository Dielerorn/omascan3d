#include "cloudview.h"

#include <cmath>

#include <QMatrix4x4>
#include <QMouseEvent>
#include <QOpenGLBuffer>
#include <QOpenGLExtraFunctions>
#include <QOpenGLFramebufferObject>
#include <QOpenGLShaderProgram>
#include <QOpenGLVertexArrayObject>
#include <QQuickOpenGLUtils>
#include <QQuickWindow>

#include "backend.h"
#include "worker.h"

namespace {

// Points go into a float target whose alpha holds log2 of their depth; the
// second pass darkens every pixel that sits behind its neighbours (eye-dome
// lighting), which shows shape without needing a normal per point.
const char *PointVertex = R"(#version 330 core
layout(location = 0) in vec4 vertex;
uniform mat4 view;
uniform mat4 projection;
uniform float pointScale;
uniform vec3 tint;
uniform float fixedSize;
out vec3 colour;
out float depth;
void main() {
    vec4 eye = view * vec4(vertex.xyz, 1.0);
    gl_Position = projection * eye;
    depth = -eye.z;
    gl_PointSize = fixedSize > 0.0 ? fixedSize : clamp(pointScale / max(depth, 1.0), 1.5, 9.0);
    // Markers and lines take the tint as it is, rebuilt pieces their own
    // shading (a negative size marks them), scan points their brightness.
    colour = fixedSize > 0.0 ? tint : fixedSize < 0.0 ? tint * vertex.w : tint * (0.62 + 0.38 * vertex.w);
})";

const char *PointFragment = R"(#version 330 core
in vec3 colour;
in float depth;
uniform float shape;  // 0 square, 1 disc, 2 ring
out vec4 fragment;
void main() {
    if (shape > 0.0) {
        vec2 c = gl_PointCoord * 2.0 - 1.0;
        float r = dot(c, c);
        if (r > 1.0 || (shape > 1.0 && r < 0.36)) discard;
    }
    fragment = vec4(colour, log2(max(depth, 1.0)));
})";

const char *ShadeVertex = R"(#version 330 core
out vec2 uv;
void main() {
    vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);
    uv = p;
    gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
})";

const char *ShadeFragment = R"(#version 330 core
in vec2 uv;
uniform sampler2D scene;
uniform vec2 pixel;
uniform vec3 background;
out vec4 fragment;
void main() {
    vec4 c = texture(scene, uv);
    if (c.a <= 0.0) { fragment = vec4(background, 1.0); return; }
    const vec2 ring[8] = vec2[8](vec2(1, 0), vec2(-1, 0), vec2(0, 1), vec2(0, -1),
                                 vec2(0.7, 0.7), vec2(-0.7, 0.7), vec2(0.7, -0.7), vec2(-0.7, -0.7));
    float response = 0.0;
    for (int i = 0; i < 8; ++i) {
        float n = texture(scene, uv + ring[i] * pixel * 2.0).a;
        // Empty neighbours are the far background, which never shades.
        if (n > 0.0) response += max(0.0, c.a - n);
    }
    float shade = exp(-response * 28.0);
    fragment = vec4(c.rgb * (0.25 + 0.75 * shade), 1.0);
})";

class Renderer : public QQuickFramebufferObject::Renderer, protected QOpenGLExtraFunctions {
public:
    QOpenGLFramebufferObject *createFramebufferObject(const QSize &size) override {
        QOpenGLFramebufferObjectFormat format;
        format.setAttachment(QOpenGLFramebufferObject::CombinedDepthStencil);
        QOpenGLFramebufferObjectFormat scene;
        scene.setAttachment(QOpenGLFramebufferObject::Depth);
        scene.setInternalTextureFormat(GL_RGBA32F);
        m_scene = std::make_unique<QOpenGLFramebufferObject>(size, scene);
        return new QOpenGLFramebufferObject(size, format);
    }

    // Runs with the window's thread paused: copy what changed since last time.
    void synchronize(QQuickFramebufferObject *item) override {
        auto *view = static_cast<CloudView *>(item);
        m_camera = view->camera();
        m_accent = view->accent();
        m_window = view->window();
        const auto buffer = view->buffer();
        if (!buffer)
            return;
        std::lock_guard lock(buffer->mutex);
        if (buffer->generation != m_generation) {
            m_generation = buffer->generation;
            m_pending.assign(buffer->vertices.begin(), buffer->vertices.end());
            m_replace = true;
            m_count = 0;
        } else if (buffer->vertices.size() / 4 > m_count + m_pending.size() / 4 && !m_replace) {
            const size_t have = (m_count + m_pending.size() / 4) * 4;
            m_pending.insert(m_pending.end(), buffer->vertices.begin() + have, buffer->vertices.end());
        }
        m_markers = buffer->markers;
        if (buffer->pieceGeneration != m_pieceGeneration) {
            m_pieceGeneration = buffer->pieceGeneration;
            m_pieces = buffer->pieces;
            m_piecesDirty = true;
        }
        m_centre = QVector3D(buffer->centre[0], buffer->centre[1], buffer->centre[2]);
        m_radius = buffer->radius;
        m_tracked = buffer->tracked;
        m_pose = QMatrix4x4(buffer->scannerPose).transposed();
    }

    void render() override {
        if (!m_ready)
            initialise();
        upload();

        const QSize size = framebufferObject()->size();
        const float aspect = float(size.width()) / std::max(1, size.height());
        const float distance = m_camera.distance > 0 ? m_camera.distance : m_radius * 2.6f;

        // The scan's own frame is the first camera's: x right, y down, z away.
        // Start from that viewpoint and orbit around the scan's centre.
        QMatrix4x4 view;
        view.translate(0, 0, -distance);
        view.translate(m_camera.pan);
        view.rotate(m_camera.pitch, 1, 0, 0);
        view.rotate(m_camera.yaw, 0, 1, 0);
        view.scale(1, -1, -1);
        view.translate(-m_centre);
        QMatrix4x4 projection;
        projection.perspective(38, aspect, std::max(1.f, distance * 0.02f), distance * 20 + m_radius * 4);

        m_scene->bind();
        glViewport(0, 0, size.width(), size.height());
        glClearColor(0, 0, 0, 0);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glEnable(GL_DEPTH_TEST);
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
        glEnable(GL_PROGRAM_POINT_SIZE);

        m_points.bind();
        m_points.setUniformValue("view", view);
        m_points.setUniformValue("projection", projection);
        // A point covers about a fifth of a millimetre of surface.
        m_points.setUniformValue("pointScale", 0.45f * size.height() / float(std::tan(19 * M_PI / 180)));
        m_points.setUniformValue("tint", QVector3D(0.86f, 0.87f, 0.90f));
        m_points.setUniformValue("fixedSize", 0.f);
        m_points.setUniformValue("shape", 0.f);
        if (m_count) {
            m_vao.bind();
            glDrawArrays(GL_POINTS, 0, GLsizei(m_count));
            m_vao.release();
        }
        if (!m_markers.empty()) {
            m_markerVao.bind();
            m_markerVbo.bind();
            m_markerVbo.allocate(m_markers.data(), int(m_markers.size() * sizeof(float)));
            glEnableVertexAttribArray(0);
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), nullptr);
            glVertexAttrib4f(0, 0, 0, 0, 1);
            m_points.setUniformValue("tint", QVector3D(m_accent.redF(), m_accent.greenF(), m_accent.blueF()));
            m_points.setUniformValue("fixedSize", 13.f);
            m_points.setUniformValue("shape", 2.f);
            glDrawArrays(GL_POINTS, 0, GLsizei(m_markers.size() / 3));
            m_markerVbo.release();
            m_markerVao.release();
        }
        drawPieces();
        if (m_tracked)
            drawScanner(view, projection);
        m_points.release();
        m_scene->release();

        framebufferObject()->bind();
        glViewport(0, 0, size.width(), size.height());
        glDisable(GL_DEPTH_TEST);
        m_shade.bind();
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, m_scene->texture());
        m_shade.setUniformValue("scene", 0);
        m_shade.setUniformValue("pixel", QVector2D(1.f / size.width(), 1.f / size.height()));
        m_shade.setUniformValue("background", QVector3D(0.055f, 0.055f, 0.063f));
        m_quadVao.bind();
        glDrawArrays(GL_TRIANGLES, 0, 3);
        m_quadVao.release();
        m_shade.release();
        glBindTexture(GL_TEXTURE_2D, 0);

        QQuickOpenGLUtils::resetOpenGLState();
    }

private:
    void initialise() {
        initializeOpenGLFunctions();
        m_points.addShaderFromSourceCode(QOpenGLShader::Vertex, PointVertex);
        m_points.addShaderFromSourceCode(QOpenGLShader::Fragment, PointFragment);
        m_points.link();
        m_shade.addShaderFromSourceCode(QOpenGLShader::Vertex, ShadeVertex);
        m_shade.addShaderFromSourceCode(QOpenGLShader::Fragment, ShadeFragment);
        m_shade.link();
        m_vao.create();
        m_vbo.create();
        m_vbo.setUsagePattern(QOpenGLBuffer::DynamicDraw);
        m_markerVao.create();
        m_markerVbo.create();
        m_markerVbo.setUsagePattern(QOpenGLBuffer::DynamicDraw);
        m_quadVao.create();
        m_pieceVao.create();
        m_pieceVbo.create();
        m_ready = true;
    }

    // Moves what synchronize() collected into the vertex buffer, growing it
    // in large steps so a live scan does not reallocate every frame.
    void upload() {
        if (m_pending.empty() && !m_replace)
            return;
        if (m_replace)
            m_all.clear();
        const size_t before = m_all.size();
        m_all.insert(m_all.end(), m_pending.begin(), m_pending.end());
        m_vao.bind();
        m_vbo.bind();
        if (m_replace || m_all.size() / 4 > m_capacity) {
            m_capacity = std::max<size_t>(m_all.size() / 4 * 3 / 2, 1 << 18);
            m_vbo.allocate(int(m_capacity * 4 * sizeof(float)));
            if (!m_all.empty())
                m_vbo.write(0, m_all.data(), int(m_all.size() * sizeof(float)));
        } else {
            m_vbo.write(int(before * sizeof(float)), m_pending.data(), int(m_pending.size() * sizeof(float)));
        }
        m_count = m_all.size() / 4;
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 4, GL_FLOAT, GL_FALSE, 4 * sizeof(float), nullptr);
        m_vbo.release();
        m_vao.release();
        m_pending.clear();
        m_replace = false;
    }

    // The rebuilt missing pieces, as solid surfaces in the accent colour.
    void drawPieces() {
        if (m_pieces.empty())
            return;
        m_pieceVao.bind();
        m_pieceVbo.bind();
        if (m_piecesDirty) {
            m_pieceVbo.allocate(m_pieces.data(), int(m_pieces.size() * sizeof(float)));
            m_piecesDirty = false;
        }
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 4, GL_FLOAT, GL_FALSE, 4 * sizeof(float), nullptr);
        m_points.setUniformValue("tint", QVector3D(m_accent.redF(), m_accent.greenF(), m_accent.blueF()));
        m_points.setUniformValue("fixedSize", -1.f);
        m_points.setUniformValue("shape", 0.f);
        glDrawArrays(GL_TRIANGLES, 0, GLsizei(m_pieces.size() / 4));
        m_pieceVbo.release();
        m_pieceVao.release();
    }

    // A small wireframe of the scanner's field of view at its current pose.
    void drawScanner(const QMatrix4x4 &view, const QMatrix4x4 &) {
        const float d = 60, w = 28, h = 18;
        const QVector3D apex = m_pose.map(QVector3D(0, 0, 0));
        const QVector3D corners[4] = {m_pose.map(QVector3D(-w, -h, d)), m_pose.map(QVector3D(w, -h, d)),
                                      m_pose.map(QVector3D(w, h, d)), m_pose.map(QVector3D(-w, h, d))};
        std::vector<float> lines;
        auto add = [&](const QVector3D &a, const QVector3D &b) {
            lines.insert(lines.end(), {a.x(), a.y(), a.z(), b.x(), b.y(), b.z()});
        };
        for (int i = 0; i < 4; ++i) {
            add(apex, corners[i]);
            add(corners[i], corners[(i + 1) % 4]);
        }
        m_markerVao.bind();
        m_markerVbo.bind();
        m_markerVbo.allocate(lines.data(), int(lines.size() * sizeof(float)));
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), nullptr);
        m_points.setUniformValue("view", view);
        m_points.setUniformValue("tint", QVector3D(m_accent.redF(), m_accent.greenF(), m_accent.blueF()));
        m_points.setUniformValue("fixedSize", 1.f);
        m_points.setUniformValue("shape", 0.f);
        glDrawArrays(GL_LINES, 0, GLsizei(lines.size() / 3));
        m_markerVbo.release();
        m_markerVao.release();
    }

    std::unique_ptr<QOpenGLFramebufferObject> m_scene;
    QOpenGLShaderProgram m_points, m_shade;
    QOpenGLVertexArrayObject m_vao, m_markerVao, m_quadVao, m_pieceVao;
    QOpenGLBuffer m_vbo, m_markerVbo, m_pieceVbo;
    bool m_ready = false;

    std::vector<float> m_pending, m_all, m_markers, m_pieces;
    quint64 m_pieceGeneration = 0;
    bool m_piecesDirty = false;
    bool m_replace = false;
    size_t m_count = 0, m_capacity = 0;
    quint64 m_generation = ~0ull;

    CloudView::Camera m_camera;
    QColor m_accent;
    QVector3D m_centre{0, 0, 300};
    float m_radius = 150;
    bool m_tracked = false;
    QMatrix4x4 m_pose;
    QQuickWindow *m_window = nullptr;
};

}  // namespace

CloudView::CloudView(QQuickItem *parent) : QQuickFramebufferObject(parent) {
    setAcceptedMouseButtons(Qt::AllButtons);
    setMirrorVertically(true);
}

QQuickFramebufferObject::Renderer *CloudView::createRenderer() const {
    return new ::Renderer;
}

void CloudView::setSource(QObject *source) {
    if (source == m_source)
        return;
    m_source = source;
    if (auto *backend = qobject_cast<Backend *>(source)) {
        m_buffer = backend->cloud();
        // Redraw whenever the worker has published something new.
        connect(backend, &Backend::cloudChanged, this, &QQuickItem::update);
    }
    emit sourceChanged();
    update();
}

void CloudView::setAccent(const QColor &accent) {
    if (accent == m_accent)
        return;
    m_accent = accent;
    emit accentChanged();
    update();
}

void CloudView::resetView() {
    m_camera = Camera();
    update();
}

void CloudView::mousePressEvent(QMouseEvent *event) {
    m_button = event->button();
    m_last = event->position();
    event->accept();
}

void CloudView::mouseMoveEvent(QMouseEvent *event) {
    const QPointF delta = event->position() - m_last;
    m_last = event->position();
    const float fitted = m_buffer ? m_buffer->radius * 2.6f : 400;
    const float distance = m_camera.distance > 0 ? m_camera.distance : fitted;
    if (m_button == Qt::LeftButton && !(event->modifiers() & Qt::ShiftModifier)) {
        m_camera.yaw += float(delta.x()) * 0.4f;
        m_camera.pitch = std::clamp(m_camera.pitch + float(delta.y()) * 0.4f, -89.f, 89.f);
    } else {
        // Move the scan with the pointer: one pixel is the same distance at
        // the scan's depth whatever the zoom.
        const float perPixel = 2 * distance * float(std::tan(19 * M_PI / 180)) / float(std::max(1.0, height()));
        m_camera.pan += QVector3D(float(delta.x()) * perPixel, -float(delta.y()) * perPixel, 0);
    }
    update();
}

void CloudView::mouseReleaseEvent(QMouseEvent *event) {
    m_button = Qt::NoButton;
    event->accept();
}

void CloudView::wheelEvent(QWheelEvent *event) {
    const float fitted = m_buffer ? m_buffer->radius * 2.6f : 400;
    const float distance = m_camera.distance > 0 ? m_camera.distance : fitted;
    m_camera.distance = std::clamp(distance * float(std::pow(0.999, event->angleDelta().y())), 5.f, 20000.f);
    update();
    event->accept();
}
