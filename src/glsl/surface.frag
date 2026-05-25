#version 330 core

in vec3 Normal;
in vec3 WorldPos;

out vec4 FragColor;

uniform vec3 uColor = vec3(0.6, 0.8, 1.0);

void main()
{
    // 方法1: 纯法线颜色
    vec3 normalColor = normalize(Normal) * 0.5 + 0.5;
    
    // 方法2: 法线影响的基础颜色
    vec3 finalColor = uColor * (normalColor * 0.5 + 0.5);
    
    // 添加一点深度感
    float depth = length(WorldPos) * 0.1;
    finalColor *= (1.0 - depth * 0.3);
    
    FragColor = vec4(finalColor, 1.0);
    
    // 可选：为背面添加不同颜色
    float facing = dot(normalize(Normal), normalize(vec3(0.0, 1.0, 0.0)));
    if (facing < 0.0)
    {
        FragColor.rgb *= 0.7;
    }
}