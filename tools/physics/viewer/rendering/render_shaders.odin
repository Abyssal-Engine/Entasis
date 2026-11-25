package rendering

VERTEX_SHADER :: `#version 330
in vec3 vertexPosition;
in vec3 vertexNormal;
in vec4 vertexColor;
in mat4 instanceTransform;
uniform mat4 mvp;
uniform float markerScale;
uniform int surface;
out vec3 normal;
out vec3 localPosition;
out vec3 localNormal;
out vec3 worldPosition;
out vec4 meshColor;
void main()
{
    normal = mat3(instanceTransform) * vertexNormal;
    localPosition = vertexPosition;
    localNormal = vertexNormal;
    meshColor = vertexColor;
    worldPosition = (instanceTransform * vec4(vertexPosition * markerScale, 1.0)).xyz;
    gl_Position = mvp * instanceTransform * vec4(vertexPosition * markerScale, 1.0);
    if (surface == 2) gl_Position.z -= 0.000001 * gl_Position.w;
}`;
FRAGMENT_SHADER_BODY :: `in vec3 normal;
in vec3 localPosition;
in vec3 localNormal;
in vec3 worldPosition;
in vec4 meshColor;
uniform vec4 color;
uniform int surface;
uniform float lineWidth;
uniform float emission;
uniform vec3 lightDirection;
uniform vec3 eyePosition;
uniform float atmosphere;
uniform float groundSurface;
uniform int materialStyle;
uniform int shadowCount;
uniform vec4 shadowSources[96];
uniform vec4 projectedShadowSources[96];
uniform float groundHeight;
out vec4 finalColor;
void main()
{
    vec3 faceNormal = gl_FrontFacing ? normal : -normal;
    float light = 0.4 + 0.6 * max(dot(normalize(faceNormal), normalize(lightDirection)), 0.0);
    vec3 pigment = color.rgb;
    if (atmosphere > 1.5 && materialStyle != 1) pigment = meshColor.rgb;
    vec3 fill = pigment * mix(light, 1.0, emission);
    if (atmosphere > 0.5)
    {
        vec3 n = normalize(faceNormal);
        vec3 view = normalize(eyePosition - worldPosition);
        float grain = fract(sin(dot(worldPosition, vec3(12.9898, 78.233, 37.719))) * 43758.5453);
        float rim = pow(1.0 - max(dot(n, view), 0.0), 3.0);
        float gloss = atmosphere > 1.5 && materialStyle != 3 ? 96.0 : 48.0;
        float specular = pow(max(dot(reflect(-normalize(lightDirection), n), view), 0.0), gloss);
        float diffuse = max(dot(n, normalize(lightDirection)), 0.0);
        fill = pigment * (vec3(0.42, 0.47, 0.55) + vec3(0.64, 0.56, 0.45) * diffuse);
        fill *= 0.985 + grain * 0.03;
        if (atmosphere < 1.5 && (materialStyle == 0 || materialStyle == 3))
        {
            vec3 mineral = worldPosition * vec3(0.71, 0.89, 0.77);
            float warp = sin(dot(mineral, vec3(0.73, 1.43, 1.11)))
                       + 0.55 * sin(dot(mineral, vec3(2.17, -1.07, 0.59)));
            float field = dot(mineral, vec3(1.37, 0.41, 1.83)) + warp * 1.45;
            float width = max(0.012, fwidth(field) * 0.65);
            float veins = 1.0 - smoothstep(0.006, 0.006 + width, abs(sin(field)));
            fill += vec3(0.025, 0.028, 0.028) * veins;
        }
        fill += vec3(0.19, 0.30, 0.40) * rim * 0.40;
        fill += vec3(0.95, 0.68, 0.35) * specular * 0.48 * (1.0 - groundSurface);
        fill = mix(fill, pigment, emission);
        if (groundSurface > 0.5)
        {
            float shade = 0.0;
            if (worldPosition.y == groundHeight)
            {
                for (int i = 0; i < shadowCount; ++i)
                {
                    vec4 projected = projectedShadowSources[i];
                    vec2 delta = worldPosition.xz - projected.xy;
                    float footprint = max(0.0, 1.0 - dot(delta, delta) / projected.z);
                    shade = max(shade, footprint * footprint / projected.w);
                }
            }
            else
            {
                for (int i = 0; i < shadowCount; ++i)
                {
                    vec4 source = shadowSources[i];
                    float height = max(0.0, source.y - worldPosition.y);
                    vec2 center = source.xz - lightDirection.xz * height / lightDirection.y;
                    float radius = source.w + height * 0.12;
                    float distanceSquared = dot(worldPosition.xz - center, worldPosition.xz - center);
                    float footprint = max(0.0, 1.0 - distanceSquared / (radius * radius * 4.0));
                    shade = max(shade, footprint * footprint / (1.0 + height * 0.10));
                }
            }
            fill *= 1.0 - shade * 0.68;
        }
        float fog = 1.0 - exp(-length(eyePosition - worldPosition) * 0.006);
        fog *= 0.35 + 0.65 * exp(-max(worldPosition.y, 0.0) * 0.09);
        fill = mix(fill, vec3(0.055, 0.075, 0.105), fog);
    }
    float edge = 0.0;
    if (boxHalfSize.x > 0.0)
    {
        vec3 distanceToFace = boxHalfSize - abs(localPosition);
        vec3 width = fwidth(localPosition) * lineWidth;
        vec2 distanceToEdge, edgeWidth;
        if (abs(localNormal.x) > 0.5)
        {
            distanceToEdge = distanceToFace.yz;
            edgeWidth = width.yz;
        }
        else if (abs(localNormal.y) > 0.5)
        {
            distanceToEdge = distanceToFace.xz;
            edgeWidth = width.xz;
        }
        else
        {
            distanceToEdge = distanceToFace.xy;
            edgeWidth = width.xy;
        }
        vec2 interior = smoothstep(vec2(0.0), edgeWidth, distanceToEdge);
        edge = 1.0 - min(interior.x, interior.y);
    }
    if (surface == 1)
    {
        if (edge < 0.01) discard;
        finalColor = vec4(color.rgb, color.a * edge);
    }
    else if (surface == 2)
    {
        finalColor = color;
    }
    else
    {
        finalColor = vec4(mix(fill, vec3(0.10, 0.09, 0.07), edge * 0.85), color.a);
    }
}`;


FRAGMENT_SHADER :: "#version 330\nuniform vec3 boxHalfSize;\n" + FRAGMENT_SHADER_BODY;
