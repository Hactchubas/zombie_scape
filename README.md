Plano de Projeto: Simulação de IA "Fugitivo vs. Zumbis"

1.0 Visão Geral do Projeto

Este documento delineia o plano técnico para o desenvolvimento do protótipo "Fugitivo vs. Zumbis", concebido para a Avaliação II da disciplina de Inteligência Computacional Aplicada a Jogos. O projeto tem como objetivo principal explorar e integrar um conjunto de técnicas clássicas de Inteligência Artificial para modelar um cenário de perseguição do tipo "Gato e Rato" em um ambiente controlado. A arquitetura proposta cria uma dinâmica de perseguição assimétrica, contrastando a IA deliberativa e estratégica do Fugitivo com a IA reativa e computacionalmente eficiente dos Zumbis, demonstrando como diferentes modelos de IA podem ser combinados para gerar complexidade com propósitos distintos.

O conceito central envolve um agente "Fugitivo" dotado de capacidade estratégica, cujo objetivo é navegar por um labirinto e encontrar a saída, enquanto é caçado por um grupo de agentes "Zumbis" puramente reativos. A dinâmica de interação entre esses agentes será governada por uma combinação de algoritmos de tomada de decisão, lógica de movimento e percepção ambiental.

As principais técnicas de IA a serem exploradas neste protótipo incluem:

* Árvores de Comportamento (BT): Para modelar a tomada de decisão hierárquica e estratégica do Fugitivo.
* Máquinas de Estados Finitos (FSM): Para governar o comportamento reativo e simples dos Zumbis.
* Lógica Fuzzy: Para introduzir nuances e realismo no controle de velocidade do Fugitivo.
*  e Dijkstra):* Para permitir a navegação inteligente dos agentes pelo labirinto.
* Steering Behaviors (Comportamentos de Direcionamento): Para criar movimentos fluidos e realistas, como perseguição, fuga e patrulha.

A seguir, apresentamos uma análise detalhada da arquitetura de software e dos modelos de IA que darão vida a cada um dos agentes.

2.0 Arquitetura dos Agentes de IA

Esta seção detalha a arquitetura de software e os modelos de IA que irão governar o comportamento do Fugitivo e dos Zumbis. Para contextualizar, adotaremos a analogia do Fugitivo como um "estrategista", capaz de planejar e adaptar suas ações, enquanto os Zumbis funcionarão como "mísseis teleguiados", seguindo um conjunto de regras reativas e eficientes. Essa distinção é fundamental para a escolha das técnicas de IA aplicadas a cada tipo de agente.

2.1 O Fugitivo (Agente Estrategista)

O Fugitivo utilizará uma arquitetura de IA sofisticada, combinando múltiplas técnicas para tomar decisões estratégicas em tempo real e adaptar seu movimento de acordo com o nível de ameaça percebido no ambiente.

Tomada de Decisão com Árvore de Comportamento (BT)

A lógica do Fugitivo será governada por uma Árvore de Comportamento (BT), cuja raiz é um nó Fallback (Seletor). Este nó funciona como uma estrutura if-elseif-else, testando seus filhos em ordem de prioridade (da esquerda para a direita) e executando o primeiro que for aplicável (que não retorne Falha). A estrutura será composta por duas subárvores principais:

1. Subárvore de Fuga: Esta subárvore possui a prioridade máxima. Sua ativação é condicionada pela proximidade de um zumbi, avaliada como "Muito Perto" por um sistema de Lógica Fuzzy. Uma vez ativada, a subárvore executa a ação de fuga. Diferente de um simples comportamento de Flee, que apenas calcularia um vetor de afastamento da posição atual do zumbi, o steering behavior de Evade é preditivo: ele antecipa a posição futura do perseguidor para traçar uma rota de escape mais inteligente.
2. Subárvore de Navegação: Esta é a subárvore padrão, executada quando não há perigo imediato. Ela é responsável por guiar o Fugitivo em direção ao seu objetivo final. Para isso, utilizará o algoritmo de pathfinding A* para calcular a rota até a saída do labirinto. O A* é a escolha ideal para o Fugitivo, pois o uso de uma heurística (como a distância em linha reta até a saída) acelera significativamente a busca por um caminho ótimo para um único destino, o que é crucial para uma fuga em tempo real.

Movimento Adaptativo com Lógica Fuzzy

Este sistema é ideal para traduzir o conceito inerentemente impreciso de 'proximidade' em uma ação concreta, permitindo que o agente reaja de forma análoga à percepção humana, em vez de depender de limiares binários e rígidos. A velocidade do Fugitivo será controlada dinamicamente por este sistema de Lógica Fuzzy, que ajusta a velocidade com base na percepção de ameaça para conferir um comportamento mais furtivo e realista.

O sistema fuzzy será definido pelos seguintes componentes:

Componente	Descrição
Variável de Entrada	"Proximidade do Zumbi" com os conjuntos fuzzy: Perto, Médio, Longe.
Variável de Saída	"Velocidade" com os conjuntos fuzzy: Lento/Stealth, Normal, Correr.

A regra de inferência principal será: se a proximidade de um zumbi for Longe, a velocidade de saída tenderá a Lento/Stealth, permitindo um deslocamento discreto. Conforme a proximidade diminui para Médio e Perto, a velocidade de saída aumentará progressivamente para Normal e Correr, respectivamente, priorizando a sobrevivência em detrimento da furtividade.

2.2 Os Zumbis (Agentes Reativos)

Em contraste com a complexidade estratégica do Fugitivo, os Zumbis serão modelados com técnicas de IA mais simples. A sua simplicidade e baixo custo computacional os tornam ideais para popular o mundo com múltiplos adversários sem degradação de performance, uma consideração chave para qualquer arquiteto de jogos.

Tomada de Decisão com Máquina de Estados Finitos (FSM)

O comportamento dos Zumbis será governado por uma Máquina de Estados Finitos (FSM) com dois estados principais:

1. Estado Vagando (Wander): Este é o estado padrão, no qual o Zumbi explora o labirinto de forma semi-aleatória. O movimento será implementado utilizando o steering behavior Wander. Em vez de simplesmente escolher um ponto aleatório, o Wander aplica forças graduais e aleatórias ao vetor de velocidade do agente, resultando em um movimento de patrulha mais orgânico e menos previsível dentro dos limites do grafo do labirinto.
2. Estado Perseguição (Pursuit): A transição para este estado ocorre quando o Fugitivo entra no campo de visão do Zumbi. Neste estado, o Zumbi passa a caçar ativamente o Fugitivo. Para uma interceptação mais eficaz, será implementado com o steering behavior de Pursuit, que, ao invés de um simples Seek em direção à posição atual do alvo, antecipa a trajetória do Fugitivo para calcular um vetor de interceptação mais inteligente e eficaz.

Navegação e Busca

Caso o Fugitivo saia do campo de visão do Zumbi enquanto este está no estado de Perseguição, o Zumbi não retornará imediatamente ao estado Vagando. Em vez disso, ele utilizará o algoritmo de Dijkstra para navegar até a última localização conhecida do Fugitivo. O algoritmo de Dijkstra é selecionado por sua robustez em encontrar o caminho mais curto garantido até o destino. Embora A* pudesse ser mais rápido, a implementação de Dijkstra serve como uma base sólida e correta para a navegação reativa. Somente se, ao chegar nesse local, o Fugitivo não for reencontrado, o Zumbi retornará ao seu estado padrão de Wander.

A lógica de cada agente está, portanto, intrinsecamente ligada à forma como eles percebem e navegam pelo ambiente da simulação.

3.0 Estrutura do Ambiente de Simulação

Uma representação ambiental bem estruturada é a espinha dorsal para o funcionamento dos algoritmos de navegação e percepção dos agentes. O ambiente precisa fornecer as informações necessárias para que os algoritmos de pathfinding calculem rotas e os steering behaviors apliquem forças de maneira coerente com as restrições físicas do cenário.

Representação do Labirinto como Grafo

Para facilitar a navegação e a tomada de decisão espacial, o labirinto será modelado matematicamente como um Grafo Ponderado. Esta abstração é ideal para algoritmos como Dijkstra e A*. Os componentes do grafo representarão elementos físicos do labirinto da seguinte forma:

* Nós: Representarão cruzamentos, fins de corredor e outros pontos de interesse onde uma decisão de caminho precisa ser tomada.
* Arestas: Representarão os corredores que conectam os nós. O peso de cada aresta corresponderá à distância ou "custo" para percorrê-la.

Por exemplo, uma intersecção em 'T' no labirinto seria um nó, e os três corredores que partem dela seriam as arestas conectadas a esse nó, com pesos correspondentes ao comprimento de cada corredor.

Componente Visual

Conforme os requisitos da avaliação, o protótipo incluirá um componente visual para demonstrar o funcionamento interno da IA. Será implementada uma visualização 2D simples, baseada em grade (grid), que exibirá em tempo real os seguintes elementos:

* As posições e movimentos dos agentes Fugitivo e Zumbis.
* A visualização do caminho calculado pelo algoritmo A*.
* A representação dos vetores de força gerados pelos Steering Behaviors (ex: vetor desired e vetor steering).

Essa representação visual será fundamental para depurar, analisar e validar o comportamento dos agentes. A aplicação de boas práticas de engenharia de software garantirá que esses componentes sejam implementados de forma robusta e modular.

4.0 Engenharia de Software e Boas Práticas

Este projeto não se resume à implementação de algoritmos de IA; ele também se concentra em construir um sistema robusto, modular e de fácil manutenção, aplicando práticas de alta qualidade em engenharia de software, conforme exigido pela avaliação.

Aplicação de Padrões de Projeto (Design Patterns)

Para garantir uma arquitetura de código limpa e extensível, serão utilizados padrões de projeto específicos para a implementação dos modelos de IA:

Modelo de IA	Padrão de Projeto	Justificativa
Árvore de Comportamento (Fugitivo)	Composite	Permite tratar nós individuais (folhas, como ações e condições) e nós compostos (como Sequence e Fallback) de maneira uniforme. Isso simplifica a construção e a travessia da árvore, tornando o código mais limpo e recursivo.
Máquina de Estados Finitos (Zumbis)	State	Encapsula o comportamento associado a cada estado (Wander, Pursuit) em objetos distintos. Esta abordagem é mais modular, limpa e fácil de estender do que uma implementação monolítica com blocos switch-case, evitando o acoplamento excessivo.

Justificativa de Tecnologia e Estratégia de Testes

A escolha da tecnologia foi guiada pela necessidade de prototipagem rápida e clareza. A linguagem Python foi selecionada por sua sintaxe simples, vasto ecossistema de bibliotecas e facilidade de implementação de conceitos de IA. Para o componente visual, o framework Pygame será utilizado, pois oferece as ferramentas necessárias para criar a visualização 2D exigida sem a complexidade de uma engine de jogos completa. Uma alternativa viável seria C# com a engine Unity, que oferece ferramentas visuais robustas para a criação de Árvores de Comportamento e Máquinas de Estado, porém com uma curva de aprendizado mais acentuada para um protótipo técnico.

A estratégia de testes será focada em garantir a corretude e a robustez do sistema. Testes unitários validarão a lógica fundamental dos algoritmos de IA isoladamente (ex: a corretude do cálculo de rotas do A*). Testes de integração verificarão cenários críticos, como: a transição do estado Wander para Pursuit no instante em que o Fugitivo entra no campo de visão; e a ativação da subárvore de Fuga na BT do Fugitivo quando a variável fuzzy 'Proximidade do Zumbi' cruza o limiar para 'Perto', garantindo a correta priorização de comportamentos.

5.0 Conclusão e Conformidade com a Avaliação

Este plano de projeto detalha a concepção de um protótipo técnico que não apenas explora, mas integra de forma coesa múltiplas técnicas de Inteligência Artificial. A arquitetura proposta cria uma dinâmica de perseguição assimétrica, onde a tomada de decisão estratégica do Fugitivo (baseada em Árvores de Comportamento e Lógica Fuzzy) contrasta com a eficiência reativa dos Zumbis (governados por uma Máquina de Estados Finitos). A navegação e o movimento de ambos são enriquecidos por algoritmos de pathfinding e steering behaviors, resultando em uma simulação com potencial para comportamentos complexos e emergentes.

Ao seguir este plano, o projeto final atenderá a todos os requisitos estipulados para a "Avaliação II". Ele não apenas utiliza, mas integra sinergicamente um rico conjunto de conceitos da disciplina — Árvores de Comportamento, Máquinas de Estado, Lógica Fuzzy, Pathfinding e Steering Behaviors — excedendo em muito o requisito mínimo de dois conceitos. Adicionalmente, o plano garante a aplicação de boas práticas de Engenharia de Software através do uso de Padrões de Projeto e de uma estratégia de testes específica, e inclui o componente visual necessário para a demonstração e validação do comportamento dos agentes de IA.

