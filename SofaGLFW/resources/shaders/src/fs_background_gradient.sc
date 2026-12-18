$input v_texcoord0, v_color0

#include <bgfx_shader.sh>

SAMPLER2D(s_texColor, 0);
// x: watermark strength; y, z: image luminances from which the watermark starts to show
// and at which it is whole (the image's background stays below y)
uniform vec4 u_watermark;

// A vertical gradient (the vertex colors) with the brightest parts of a tiled image (the
// SOFA logos) lightening it as a watermark: SceneRendererBGFX::setBackgroundGradient.
void main()
{
    vec3 texel = texture2D(s_texColor, v_texcoord0).rgb;
    float luminance = dot(texel, vec3(0.299, 0.587, 0.114));
    float mark = saturate((luminance - u_watermark.y) / (u_watermark.z - u_watermark.y));
    vec3 color = v_color0.rgb + u_watermark.x * mark * (vec3_splat(1.0) - v_color0.rgb);
    gl_FragColor = vec4(color, 1.0);
}
