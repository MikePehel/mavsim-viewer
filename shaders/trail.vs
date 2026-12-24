#version 330

in vec3 vertexPosition;
in vec3 trailDir;
in vec4 trailColor;
in vec2 trailSideSeq;

uniform mat4 mvp;
uniform vec3 camPos;
uniform vec4 flatColor;   // rgb replaces the stored color by the weight in a
uniform vec3 fade;        // oldest sample number, 1 / sample count, newest alpha

out vec4 fragColor;

void main() {
    vec3 toCam = camPos - vertexPosition;
    vec3 perp = cross(trailDir, toCam);
    float len = length(perp);
    perp = len > 0.001 ? perp / len : vec3(0.0);
    // about 2.5 px on screen, clamped
    float hw = clamp(length(toCam) * 0.0014, 0.012, 1.0);
    float age = (trailSideSeq.y - fade.x) * fade.y;
    fragColor = vec4(mix(trailColor.rgb, flatColor.rgb, flatColor.a), age * fade.z);
    gl_Position = mvp * vec4(vertexPosition + perp * hw * trailSideSeq.x, 1.0);
}
