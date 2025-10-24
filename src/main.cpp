#include <SFML/Graphics.hpp>
#include "particle.hpp"

int main()
{
    // create the window
    sf::RenderWindow window(sf::VideoMode({
        static_cast<unsigned int>(Config::WINDOW_WIDTH),
        static_cast<unsigned int>(Config::WINDOW_HEIGHT)
    }), "Particle System Simulation");

    ParticleSystem system(30);
    ParticleRender renderer(system);

    // run the program as long as the window is open
    while (window.isOpen())
    {
        // check all the window's events that were triggered since the last iteration of the loop
        while (const std::optional event = window.pollEvent())
        {
            // "close requested" event: we close the window
            if (event->is<sf::Event::Closed>())
                window.close();
        }

        system.update(0.016f); // Assuming ~60 FPS, so about 16ms per frame
        renderer.update(system);

        // clear the window with black color
        window.clear(sf::Color::Black);

        renderer.draw(window);

        // end the current frame
        window.display();
    }
}