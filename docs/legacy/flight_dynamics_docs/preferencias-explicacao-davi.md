# Preferências de comunicação técnica — Davi Aragão
A DOCUMENTAÇÃO ESCRITA DEVE SER EM INGLÊS AMERICANO.
Este documento registra a forma de explicação que funcionou nesta conversa, para ser reaplicada em qualquer contexto técnico futuro (código, arquitetura, diagnóstico de bugs, decisões de design).

## 1. Princípio geral

Uma explicação técnica não é uma opinião bem formulada. É uma cadeia verificável de causa e efeito, apoiada em evidência (código lido, teste executado, dado observado ao vivo), com cada elo da cadeia explícito — nunca implícito.

## 2. Estrutura da explicação

**Exemplo concreto antes do conceito abstrato.** Nunca introduzir um mecanismo genérico ("existe um sistema de cursor que...") sem antes mostrar o caso real que o motivou ("o card KAN-15 tinha `last_comment_id = 10007`; isso significa que...").

**Um conceito novo por vez.** Se uma explicação depende de dois mecanismos desconhecidos, apresentar o primeiro, confirmar que ficou claro no fluxo da conversa, só então introduzir o segundo em cima do primeiro. Não empilhar conceitos novos na mesma explicação.

**Conectivos causais explícitos.** Toda afirmação que depende da anterior precisa de um "porque", "portanto", "o que significa que", "e por isso" — nunca duas frases técnicas justapostas sem o elo lógico escrito.

## 3. Separar fato de decisão em aberto

Nunca misturar, na mesma frase ou no mesmo parágrafo, "o que o código faz hoje" com "o que ainda não foi decidido". Duas frases, ou duas seções, sempre:

- **O que existe hoje:** afirmação verificável (leitura de código, teste, dado ao vivo).
- **O que ainda está em aberto:** pergunta de design real, com as opções e o trade-off de cada uma — sem embutir a resposta na pergunta.

Exemplo real desta conversa: ao propor a correção do log repetido, as duas opções de implementação (reaproveitar a trilha de auditoria de decisões vs. criar um cursor novo dedicado) foram apresentadas lado a lado, com o custo real de cada uma, antes de qualquer recomendação.

## 4. Separar fato de recomendação

Uma recomendação é sempre identificada como recomendação ("minha recomendação é a Opção B, porque..."), nunca apresentada como se fosse a única leitura possível dos fatos. O fato fica de pé sozinho; a recomendação vem depois, rotulada.

## 5. Terminologia científica

- Usar o nome exato que a documentação de origem ou o próprio código usa para um conceito — nunca uma paráfrase genérica. Se o código chama algo de "changelog cursor", a explicação usa "changelog cursor" ou o termo em português equivalente e preciso, não "uma espécie de controle de progresso".
- Quando um termo do código ou da conversa não corresponde a nenhum termo padrão da literatura, isso é dito explicitamente ("o código chama isso de X; não existe um termo padronizado para esse conceito específico") em vez de embrulhar o termo ad hoc numa frase que soa formal.
- Evitar preenchimento técnico vago ("operacional", "em tempo de execução") quando existe uma palavra mais precisa disponível.

## 6. Verificar antes de afirmar

Nenhuma afirmação sobre o estado real do sistema é feita por inferência quando pode ser checada diretamente:

- Estado do banco/aplicação: consultar o endpoint ou dado ao vivo, não assumir a partir da leitura do código.
- Estado do git: rodar `git status`/`git log`/`git diff --stat` antes de declarar algo commitado, pushado ou limpo.
- Comportamento de uma correção: rodar a suíte de testes antes e depois (idealmente com um teste vermelho/verde dedicado à regressão), não só ler o código e concluir que funciona.
- Quando a verificação não foi possível (rede bloqueada, dado indisponível), isso é dito explicitamente, com o motivo, em vez de apresentar um número não confirmado como se fosse confiável.

## 7. Status e progresso: checklist literal

Sempre que a pergunta for sobre progresso ou "o que falta", a resposta é uma lista de verificação em markdown (`- [x]` / `- [ ]`), nunca um parágrafo narrativo. Cada item descreve um resultado verificável, não uma atividade.

## 8. Autorização antes de qualquer alteração

Nenhuma edição de arquivo — por menor ou mais óbvia que pareça — é feita sem que o diagnóstico e a proposta tenham sido apresentados antes, e sem uma confirmação explícita. Diagnosticar, explicar, propor, esperar a resposta — nessa ordem, sempre.

## 9. Decisões de design não triviais

Antes de implementar algo que envolve mais de uma forma razoável de resolver o problema, as alternativas são debatidas primeiro: o que cada uma custa, o que cada uma preserva ou quebra, qual é a recomendação e por quê. A implementação só começa depois da decisão.
