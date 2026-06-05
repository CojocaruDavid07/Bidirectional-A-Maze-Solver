#include <SFML/Graphics.hpp>
#include <vector>
#include <queue>
#include <algorithm>
#include <random>
#include <optional>
#include <iostream>
#include <cmath>

using namespace std;

const int CELL_SIZE = 20;

struct Node
{
    int r;
    int c;
    int f;
};

struct CompareNode
{
    bool operator()(const Node& a, const Node& b) const
    {
        return a.f > b.f;
    }
};

class MazeSolver
{
private:

    int rows;
    int cols;

    vector<vector<int>> grid;

    vector<vector<int>> gForward;
    vector<vector<int>> gBackward;

    vector<vector<bool>> closedForward;
    vector<vector<bool>> closedBackward;

    vector<vector<bool>> openForward;
    vector<vector<bool>> openBackward;

    vector<vector<pair<int, int>>> parentForward;
    vector<vector<pair<int, int>>> parentBackward;

    priority_queue<Node, vector<Node>, CompareNode> openSetForward;
    priority_queue<Node, vector<Node>, CompareNode> openSetBackward;

    vector<pair<int, int>> finalPath;

    int bestCost;

    pair<int, int> meetingNode;

    bool solved;
    bool pathFound;

    int startR;
    int startC;

    int goalR;
    int goalC;

    mt19937 rng;

    const int INF = 1e9;

    int dr[4] = { -1, 1, 0, 0 };
    int dc[4] = { 0, 0, -1, 1 };

public:

    MazeSolver(int r, int c)
    {
        rng.seed(random_device{}());

        rows = r;
        cols = c;

        generateMaze();
    }

    int heuristicForward(int r, int c)
    {
        return abs(goalR - r) + abs(goalC - c);
    }

    int heuristicBackward(int r, int c)
    {
        return abs(startR - r) + abs(startC - c);
    }

    void generateMaze()
    {
        rows |= 1;
        cols |= 1;

        grid.assign(rows, vector<int>(cols, 1));

        recursiveBacktracking(1, 1);

        startR = 1;
        startC = 1;

        goalR = rows - 2;
        goalC = cols - 2;

        grid[startR][startC] = 0;
        grid[goalR][goalC] = 0;

        resetSolver();
    }

    void recursiveBacktracking(int r, int c)
    {
        grid[r][c] = 0;

        vector<int> dirs = { 0,1,2,3 };

        shuffle(dirs.begin(), dirs.end(), rng);

        for (int dir : dirs)
        {
            int nr = r + dr[dir] * 2;
            int nc = c + dc[dir] * 2;

            if (nr <= 0 || nr >= rows - 1 ||
                nc <= 0 || nc >= cols - 1)
            {
                continue;
            }

            if (grid[nr][nc] == 1)
            {
                grid[r + dr[dir]][c + dc[dir]] = 0;

                recursiveBacktracking(nr, nc);
            }
        }
    }

    void resetSolver()
    {
        while (!openSetForward.empty())
            openSetForward.pop();

        while (!openSetBackward.empty())
            openSetBackward.pop();

        gForward.assign(rows, vector<int>(cols, INF));
        gBackward.assign(rows, vector<int>(cols, INF));

        closedForward.assign(rows, vector<bool>(cols, false));
        closedBackward.assign(rows, vector<bool>(cols, false));

        openForward.assign(rows, vector<bool>(cols, false));
        openBackward.assign(rows, vector<bool>(cols, false));

        parentForward.assign(rows,
            vector<pair<int, int>>(cols, { -1,-1 }));

        parentBackward.assign(rows,
            vector<pair<int, int>>(cols, { -1,-1 }));

        gForward[startR][startC] = 0;
        gBackward[goalR][goalC] = 0;

        openSetForward.push({
            startR,
            startC,
            heuristicForward(startR, startC)
            });

        openSetBackward.push({
            goalR,
            goalC,
            heuristicBackward(goalR, goalC)
            });

        openForward[startR][startC] = true;
        openBackward[goalR][goalC] = true;

        solved = false;
        pathFound = false;

        bestCost = INF;

        meetingNode = { -1,-1 };

        finalPath.clear();
    }

    bool isSolved() const
    {
        return solved;
    }

    void reconstructPath()
    {
        finalPath.clear();

        if (meetingNode.first == -1)
            return;

        vector<pair<int, int>> forwardPart;
        vector<pair<int, int>> backwardPart;

        int r = meetingNode.first;
        int c = meetingNode.second;

        while (!(r == startR && c == startC))
        {
            forwardPart.push_back({ r,c });

            auto p = parentForward[r][c];

            r = p.first;
            c = p.second;
        }

        forwardPart.push_back({ startR,startC });

        reverse(forwardPart.begin(), forwardPart.end());

        r = meetingNode.first;
        c = meetingNode.second;

        while (!(r == goalR && c == goalC))
        {
            auto p = parentBackward[r][c];

            r = p.first;
            c = p.second;

            backwardPart.push_back({ r,c });
        }

        finalPath = forwardPart;

        finalPath.insert(
            finalPath.end(),
            backwardPart.begin(),
            backwardPart.end()
        );

        pathFound = true;
    }

    void expandForward()
    {
        if (openSetForward.empty())
            return;

        Node current = openSetForward.top();
        openSetForward.pop();

        int r = current.r;
        int c = current.c;

        if (closedForward[r][c])
            return;

        closedForward[r][c] = true;

        if (closedBackward[r][c])
        {
            int cost = gForward[r][c] + gBackward[r][c];

            if (cost < bestCost)
            {
                bestCost = cost;
                meetingNode = { r,c };
            }
        }

        for (int i = 0; i < 4; i++)
        {
            int nr = r + dr[i];
            int nc = c + dc[i];

            if (nr < 0 || nr >= rows ||
                nc < 0 || nc >= cols)
            {
                continue;
            }

            if (grid[nr][nc] == 1)
                continue;

            if (closedForward[nr][nc])
                continue;

            int ng = gForward[r][c] + 1;

            if (ng < gForward[nr][nc])
            {
                gForward[nr][nc] = ng;

                parentForward[nr][nc] = { r,c };

                int f = ng + heuristicForward(nr, nc);

                openSetForward.push({ nr,nc,f });

                openForward[nr][nc] = true;
            }
        }
    }

    void expandBackward()
    {
        if (openSetBackward.empty())
            return;

        Node current = openSetBackward.top();
        openSetBackward.pop();

        int r = current.r;
        int c = current.c;

        if (closedBackward[r][c])
            return;

        closedBackward[r][c] = true;

        if (closedForward[r][c])
        {
            int cost = gForward[r][c] + gBackward[r][c];

            if (cost < bestCost)
            {
                bestCost = cost;
                meetingNode = { r,c };
            }
        }

        for (int i = 0; i < 4; i++)
        {
            int nr = r + dr[i];
            int nc = c + dc[i];

            if (nr < 0 || nr >= rows ||
                nc < 0 || nc >= cols)
            {
                continue;
            }

            if (grid[nr][nc] == 1)
                continue;

            if (closedBackward[nr][nc])
                continue;

            int ng = gBackward[r][c] + 1;

            if (ng < gBackward[nr][nc])
            {
                gBackward[nr][nc] = ng;

                parentBackward[nr][nc] = { r,c };

                int f = ng + heuristicBackward(nr, nc);

                openSetBackward.push({ nr,nc,f });

                openBackward[nr][nc] = true;
            }
        }
    }

    void step()
    {
        if (solved)
            return;

        if (openSetForward.empty() ||
            openSetBackward.empty())
        {
            solved = true;
            return;
        }

        expandForward();
        expandBackward();

        if (meetingNode.first != -1)
        {
            solved = true;
            reconstructPath();
        }
    }

    void draw(sf::RenderWindow& window)
    {
        for (int r = 0; r < rows; r++)
        {
            for (int c = 0; c < cols; c++)
            {
                sf::RectangleShape rect({
                    static_cast<float>(CELL_SIZE - 1),
                    static_cast<float>(CELL_SIZE - 1)
                    });

                rect.setPosition({
                    static_cast<float>(c * CELL_SIZE),
                    static_cast<float>(r * CELL_SIZE)
                    });

                if (grid[r][c] == 1)
                {
                    rect.setFillColor(sf::Color::Black);
                }
                else
                {
                    rect.setFillColor(sf::Color::White);

                    if (openForward[r][c])
                    {
                        rect.setFillColor(
                            sf::Color(100, 150, 255));
                    }

                    if (openBackward[r][c])
                    {
                        rect.setFillColor(
                            sf::Color(255, 150, 150));
                    }

                    if (closedForward[r][c])
                    {
                        rect.setFillColor(
                            sf::Color(50, 100, 255));
                    }

                    if (closedBackward[r][c])
                    {
                        rect.setFillColor(
                            sf::Color(255, 100, 100));
                    }
                }

                if (r == startR && c == startC)
                {
                    rect.setFillColor(sf::Color::Green);
                }

                if (r == goalR && c == goalC)
                {
                    rect.setFillColor(sf::Color::Red);
                }

                for (auto& p : finalPath)
                {
                    if (p.first == r && p.second == c)
                    {
                        rect.setFillColor(
                            sf::Color::Yellow);
                    }
                }

                window.draw(rect);
            }
        }
    }
};

int main()
{
    int mazeRows = 31;
    int mazeCols = 41;

    MazeSolver solver(mazeRows, mazeCols);

    int windowWidth = mazeCols * CELL_SIZE;
    int windowHeight = mazeRows * CELL_SIZE;

    sf::RenderWindow window(
        sf::VideoMode({
            static_cast<unsigned int>(windowWidth),
            static_cast<unsigned int>(windowHeight)
            }),
        "Bidirectional A* Maze Solver - SFML 3"
    );

    window.setFramerateLimit(60);

    sf::Clock clock;

    while (window.isOpen())
    {
        while (const optional event = window.pollEvent())
        {
            if (event->is<sf::Event::Closed>())
            {
                window.close();
            }

            if (const auto* keyPressed =
                event->getIf<sf::Event::KeyPressed>())
            {
                if (keyPressed->code ==
                    sf::Keyboard::Key::Escape)
                {
                    window.close();
                }

                if (keyPressed->code ==
                    sf::Keyboard::Key::R)
                {
                    solver.generateMaze();
                }

                if (keyPressed->code ==
                    sf::Keyboard::Key::Space)
                {
                    solver.resetSolver();
                }
            }
        }

        if (!solver.isSolved())
        {
            if (clock.getElapsedTime().asMilliseconds() > 20)
            {
                solver.step();
                clock.restart();
            }
        }

        window.clear(sf::Color::White);

        solver.draw(window);

        window.display();
    }

    return 0;
}